//! PMSM Workbench — 高速免芯片表 ARM SWD SEGGER RTT 三通道 TCP 桥接器 (`pmsm-rtt-bridge`)
//!
//! 特性：
//! 1. 直接基于 `probe-rs` 通用 ARM SWD (`attach_to_unspecified` + `ArmDebugInterface` MEM-AP)，
//!    不依赖目标芯片 YAML / Flash 算法，天然兼容 STM32C562RET6 等新款及任意 Cortex-M MCU；
//! 2. 非侵入式挂载（不 halt、不 reset、不触碰调试断点核），运行中直接经 AHB-AP 批量读写 SRAM；
//! 3. 每拍仅用单次 168 B 批量读刷新全部通道游标，再以整块突发方式拉空 Up 环（最高 16 KB/次），
//!    在 USB-HS CMSIS-DAP v2 上稳定跑满 20 kHz × 32 B (640 KB/s) 零丢包；
//! 4. 监听 stdin EOF（父进程任何方式退出包括 SIGKILL / 任务管理器强杀均由内核立即关闭管道），
//!    毫秒级退出并干净释放 SWD 探针，彻底杜绝孤儿进程锁死 DAPLink。

mod cmsis_dap_v2;

use std::collections::VecDeque;
use std::env;
use std::io::{self, ErrorKind, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::process;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;
use std::time::{Duration, Instant};

use cmsis_dap_v2::CmsisDapV2Turbo;
use probe_rs::architecture::arm::ap::{ApClass, ApRegister, ApType, IDR};
use probe_rs::architecture::arm::dp::DpAddress;
use probe_rs::architecture::arm::memory::ArmMemoryInterface;
use probe_rs::architecture::arm::sequences::DefaultArmSequence;
use probe_rs::architecture::arm::{ArmDebugInterface, FullyQualifiedApAddress};
use probe_rs::probe::list::Lister;
use probe_rs::probe::WireProtocol;

#[cfg(windows)]
#[link(name = "winmm")]
extern "system" {
    fn timeBeginPeriod(u_period: u32) -> u32;
    fn timeEndPeriod(u_period: u32) -> u32;
}

#[cfg(windows)]
struct WinTimerGuard;

#[cfg(windows)]
impl WinTimerGuard {
    fn enable_1ms() -> Self {
        unsafe {
            let _ = timeBeginPeriod(1);
        }
        Self
    }
}

#[cfg(windows)]
impl Drop for WinTimerGuard {
    fn drop(&mut self) {
        unsafe {
            let _ = timeEndPeriod(1);
        }
    }
}

const RTT_MAGIC: &[u8; 16] = b"SEGGER RTT\0\0\0\0\0\0";
const RTT_HEADER_BYTES: u32 = 24;
const RTT_DESC_BYTES: u32 = 24;
const MAX_CH_CAP: usize = 16;
const SCAN_CHUNK_BYTES: usize = 8192;
const MAX_UP_BURST_BYTES: usize = 16384;
const MAX_DOWN_QUEUE_BYTES: usize = 8192;
const STREAM_RING_MIN_SIZE: u32 = 4096;
const STREAM_BATCH_TARGET_BYTES: usize = 2048;
const STREAM_MAX_DEFER_MS: u64 = 3;

#[derive(Debug)]
struct Config {
    speed_khz: u32,
    ram_addr: u64,
    ram_size: u64,
    poll_us: u64,
    channels: Vec<(usize, u16)>,
    probe_filter: Option<String>,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            speed_khz: 24_000,
            ram_addr: 0x2000_0000,
            ram_size: 0x0002_0000,
            poll_us: 300,
            channels: vec![(0, 19090), (1, 19091), (2, 19092)],
            probe_filter: None,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct RttRingMeta {
    desc_addr: u64,
    buf_addr: u64,
    size: u32,
}

struct ChannelEndpoint {
    ch_idx: usize,
    listener: TcpListener,
    client: Option<TcpStream>,
    tx_to_target: VecDeque<u8>,
    last_up_flush: Instant,
}

impl ChannelEndpoint {
    fn new(ch_idx: usize, port: u16) -> io::Result<Self> {
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        listener.set_nonblocking(true)?;
        Ok(Self {
            ch_idx,
            listener,
            client: None,
            tx_to_target: VecDeque::with_capacity(1024),
            last_up_flush: Instant::now(),
        })
    }

    fn poll_accept_and_read(&mut self) {
        // 接受新客户端连接（若已有旧连接，先平滑替换，兼容上位机快速重连）
        loop {
            match self.listener.accept() {
                Ok((stream, _peer)) => {
                    let _ = stream.set_nodelay(true);
                    let _ = stream.set_nonblocking(true);
                    self.tx_to_target.clear();
                    self.client = Some(stream);
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                Err(_) => break,
            }
        }

        // 非阻塞读取上位机下行字节（Modbus 请求 / ?PMSM:ID\n）
        let mut disconnect = false;
        if let Some(ref mut stream) = self.client {
            let mut tmp = [0u8; 2048];
            loop {
                if self.tx_to_target.len() >= MAX_DOWN_QUEUE_BYTES {
                    break;
                }
                match stream.read(&mut tmp) {
                    Ok(0) => {
                        disconnect = true;
                        break;
                    }
                    Ok(n) => {
                        self.tx_to_target.extend(&tmp[..n]);
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => break,
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => {
                        disconnect = true;
                        break;
                    }
                }
            }
        }
        if disconnect {
            self.client = None;
            self.tx_to_target.clear();
        }
    }

    fn write_to_client(&mut self, data: &[u8]) {
        if data.is_empty() {
            return;
        }
        let mut disconnect = false;
        if let Some(ref mut stream) = self.client {
            let mut written = 0usize;
            let mut spins = 0u32;
            while written < data.len() {
                match stream.write(&data[written..]) {
                    Ok(0) => {
                        disconnect = true;
                        break;
                    }
                    Ok(n) => {
                        written += n;
                        spins = 0;
                    }
                    Err(e) if e.kind() == ErrorKind::WouldBlock => {
                        spins += 1;
                        if spins > 200 {
                            // 对端长时间不读时丢弃本批，避免阻塞 SWD 轮询
                            break;
                        }
                        thread::sleep(Duration::from_micros(100));
                    }
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => {
                        disconnect = true;
                        break;
                    }
                }
            }
        }
        if disconnect {
            self.client = None;
            self.tx_to_target.clear();
        }
    }
}

fn parse_u64_radix(s: &str) -> Result<u64, String> {
    let t = s.trim();
    if let Some(hex) = t.strip_prefix("0x").or_else(|| t.strip_prefix("0X")) {
        u64::from_str_radix(hex, 16).map_err(|e| format!("invalid hex '{s}': {e}"))
    } else {
        t.parse::<u64>().map_err(|e| format!("invalid int '{s}': {e}"))
    }
}

fn parse_args() -> Result<Config, String> {
    let mut cfg = Config::default();
    let mut explicit_channels: Vec<(usize, u16)> = Vec::new();
    let args: Vec<String> = env::args().collect();
    let mut i = 1usize;
    while i < args.len() {
        let flag = args[i].as_str();
        let next = |idx: &mut usize| -> Result<String, String> {
            *idx += 1;
            args.get(*idx)
                .cloned()
                .ok_or_else(|| format!("missing value for {flag}"))
        };
        match flag {
            "--speed" => {
                cfg.speed_khz = next(&mut i)?
                    .parse::<u32>()
                    .map_err(|e| format!("invalid --speed: {e}"))?;
            }
            "--ram-addr" => {
                cfg.ram_addr = parse_u64_radix(&next(&mut i)?)?;
            }
            "--ram-size" => {
                cfg.ram_size = parse_u64_radix(&next(&mut i)?)?;
            }
            "--poll-us" => {
                cfg.poll_us = next(&mut i)?
                    .parse::<u64>()
                    .map_err(|e| format!("invalid --poll-us: {e}"))?
                    .max(50);
            }
            "--channel" => {
                let raw = next(&mut i)?;
                let (ch_s, port_s) = raw
                    .split_once(':')
                    .ok_or_else(|| format!("--channel expects <ch>:<port>, got '{raw}'"))?;
                let ch: usize = ch_s
                    .parse()
                    .map_err(|e| format!("invalid channel index '{ch_s}': {e}"))?;
                let port: u16 = port_s
                    .parse()
                    .map_err(|e| format!("invalid TCP port '{port_s}': {e}"))?;
                explicit_channels.push((ch, port));
            }
            "--probe" => {
                cfg.probe_filter = Some(next(&mut i)?);
            }
            "--list-probes" => {
                let lister = Lister::new();
                for p in lister.list_all() {
                    let serial = p.serial_number.unwrap_or_default();
                    println!(
                        "PROBE vid=0x{:04x} pid=0x{:04x} serial={} name={}",
                        p.vendor_id, p.product_id, serial, p.identifier
                    );
                }
                process::exit(0);
            }
            "--version" => {
                println!("pmsm-rtt-bridge {}", env!("CARGO_PKG_VERSION"));
                process::exit(0);
            }
            "--help" | "-h" => {
                println!(
                    "Usage: pmsm-rtt-bridge [--list-probes] [--speed KHZ] [--ram-addr HEX] [--ram-size HEX] [--poll-us US] [--channel CH:PORT]..."
                );
                process::exit(0);
            }
            other => return Err(format!("unknown argument: {other}")),
        }
        i += 1;
    }
    if !explicit_channels.is_empty() {
        cfg.channels = explicit_channels;
    }
    Ok(cfg)
}

fn spawn_stdin_eof_watcher(stop: Arc<AtomicBool>) {
    thread::Builder::new()
        .name("stdin-eof".into())
        .spawn(move || {
            let mut stdin = io::stdin();
            let mut buf = [0u8; 64];
            loop {
                match stdin.read(&mut buf) {
                    Ok(0) => {
                        stop.store(true, Ordering::SeqCst);
                        break;
                    }
                    Ok(n) => {
                        if buf[..n].windows(4).any(|w| w == b"quit") {
                            stop.store(true, Ordering::SeqCst);
                            break;
                        }
                    }
                    Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                    Err(_) => {
                        stop.store(true, Ordering::SeqCst);
                        break;
                    }
                }
            }
        })
        .ok();
}

fn select_mem_ap(arm: &mut dyn ArmDebugInterface) -> Result<FullyQualifiedApAddress, String> {
    // 遍历 ADIv5 AP#0..AP#7，通过 IDR 精确识别挂载系统内存总线的 AHB/AXI MEM-AP
    // （如 STM32H5/C5/U5 上 AP#0 为 APB 调试总线，AP#1 才是挂载 SRAM 的 AHB3-AP；
    //   STM32F4/G4 上 AP#0 即为 AHB3-AP）。
    let mut fallback_ap: Option<FullyQualifiedApAddress> = None;
    for ap_idx in 0u8..8u8 {
        let ap = FullyQualifiedApAddress::v1_with_default_dp(ap_idx);
        let raw_idr = match arm.read_raw_ap_register(&ap, IDR::ADDRESS) {
            Ok(v) if v != 0 => v,
            _ => continue,
        };
        let Ok(idr) = IDR::try_from(raw_idr) else {
            continue;
        };
        if idr.CLASS != ApClass::MemAp {
            continue;
        }
        let is_system_bus = matches!(
            idr.TYPE,
            ApType::AmbaAhb3
                | ApType::AmbaAhb5
                | ApType::AmbaAhb5Hprot
                | ApType::AmbaAxi3Axi4
                | ApType::AmbaAxi5
        );
        if is_system_bus && arm.memory_interface(&ap).is_ok() {
            return Ok(ap);
        }
        if fallback_ap.is_none() && arm.memory_interface(&ap).is_ok() {
            fallback_ap = Some(ap);
        }
    }
    fallback_ap.ok_or_else(|| "未在目标 ARM DP 上找到可用的系统总线 MEM-AP (AHB/AXI-AP)".to_string())
}

trait SwdMem {
    fn read_u32_bulk(&mut self, addr: u64, out: &mut [u32]) -> Result<(), String>;
    fn read_bytes(&mut self, addr: u64, dst: &mut [u8], scratch: &mut [u32]) -> Result<(), String>;
    fn write_word_32(&mut self, addr: u64, val: u32) -> Result<(), String>;
    fn write_bytes(&mut self, addr: u64, data: &[u8]) -> Result<(), String>;
    fn write_down_ring_commit(
        &mut self,
        buf_addr: u64,
        wr: u32,
        size: u32,
        data: &[u8],
        wr_off_addr: u64,
    ) -> Result<(), String> {
        let first = data.len().min((size - wr) as usize);
        self.write_bytes(buf_addr + wr as u64, &data[..first])?;
        if first < data.len() {
            self.write_bytes(buf_addr, &data[first..])?;
        }
        let new_wr = (wr + data.len() as u32) % size;
        self.write_word_32(wr_off_addr, new_wr)
    }
}

impl SwdMem for CmsisDapV2Turbo {
    fn read_u32_bulk(&mut self, addr: u64, out: &mut [u32]) -> Result<(), String> {
        CmsisDapV2Turbo::read_u32_bulk(self, addr, out)
    }

    fn read_bytes(&mut self, addr: u64, dst: &mut [u8], scratch: &mut [u32]) -> Result<(), String> {
        CmsisDapV2Turbo::read_bytes(self, addr, dst, scratch)
    }

    fn write_word_32(&mut self, addr: u64, val: u32) -> Result<(), String> {
        CmsisDapV2Turbo::write_word_32(self, addr, val)
    }

    fn write_bytes(&mut self, addr: u64, data: &[u8]) -> Result<(), String> {
        CmsisDapV2Turbo::write_bytes(self, addr, data)
    }

    fn write_down_ring_commit(
        &mut self,
        buf_addr: u64,
        wr: u32,
        size: u32,
        data: &[u8],
        wr_off_addr: u64,
    ) -> Result<(), String> {
        CmsisDapV2Turbo::write_down_ring_commit(self, buf_addr, wr, size, data, wr_off_addr)
    }
}

struct ProbeRsMem<'a> {
    inner: Box<dyn ArmMemoryInterface + 'a>,
}

impl SwdMem for ProbeRsMem<'_> {
    fn read_u32_bulk(&mut self, addr: u64, out: &mut [u32]) -> Result<(), String> {
        self.inner
            .read_32(addr, out)
            .map_err(|e| format!("{e}"))
    }

    fn read_bytes(&mut self, addr: u64, dst: &mut [u8], scratch: &mut [u32]) -> Result<(), String> {
        let len = dst.len();
        if len == 0 {
            return Ok(());
        }
        if (addr & 3) == 0 && (len & 3) == 0 {
            let nwords = len / 4;
            if nwords <= scratch.len() {
                self.inner
                    .read_32(addr, &mut scratch[..nwords])
                    .map_err(|e| format!("{e}"))?;
                for (chunk, &w) in dst.chunks_exact_mut(4).zip(scratch[..nwords].iter()) {
                    chunk.copy_from_slice(&w.to_le_bytes());
                }
                return Ok(());
            }
        }
        self.inner.read(addr, dst).map_err(|e| format!("{e}"))
    }

    fn write_word_32(&mut self, addr: u64, val: u32) -> Result<(), String> {
        self.inner
            .write_word_32(addr, val)
            .map_err(|e| format!("{e}"))
    }

    fn write_bytes(&mut self, addr: u64, data: &[u8]) -> Result<(), String> {
        self.inner.write_8(addr, data).map_err(|e| format!("{e}"))
    }
}

fn scan_rtt_control_block<M: SwdMem>(
    mem: &mut M,
    ram_addr: u64,
    ram_size: u64,
) -> Result<Option<(u64, usize, usize)>, String> {
    let mut chunk = vec![0u8; SCAN_CHUNK_BYTES];
    let mut scratch = vec![0u32; SCAN_CHUNK_BYTES / 4 + 2];
    let mut offset = 0u64;
    while offset < ram_size {
        let len = ((ram_size - offset) as usize).min(SCAN_CHUNK_BYTES);
        let addr = ram_addr + offset;
        mem.read_bytes(addr, &mut chunk[..len], &mut scratch)
            .map_err(|e| format!("SRAM scan read failed at 0x{addr:08x}: {e}"))?;

        let mut pos = 0usize;
        while pos + 24 <= len {
            if &chunk[pos..pos + 16] == RTT_MAGIC {
                let max_up = u32::from_le_bytes(chunk[pos + 16..pos + 20].try_into().unwrap()) as usize;
                let max_down = u32::from_le_bytes(chunk[pos + 20..pos + 24].try_into().unwrap()) as usize;
                if (1..=MAX_CH_CAP).contains(&max_up) && (1..=MAX_CH_CAP).contains(&max_down) {
                    return Ok(Some((addr + pos as u64, max_up, max_down)));
                }
            }
            pos += 4;
        }
        // 避免块边界截断 24 B 头，向前留 24 B 重叠
        if len < SCAN_CHUNK_BYTES {
            break;
        }
        offset += (len - 24) as u64;
    }
    Ok(None)
}

fn read_ring_descriptors<M: SwdMem>(
    mem: &mut M,
    cb_addr: u64,
    max_up: usize,
    max_down: usize,
) -> Result<(Vec<RttRingMeta>, Vec<RttRingMeta>), String> {
    let total_bytes = RTT_HEADER_BYTES as usize + (max_up + max_down) * RTT_DESC_BYTES as usize;
    let total_words = total_bytes / 4;
    let mut words = vec![0u32; total_words];
    mem.read_u32_bulk(cb_addr, &mut words)
        .map_err(|e| format!("read RTT descriptors failed: {e}"))?;

    let mut ups = Vec::with_capacity(max_up);
    for i in 0..max_up {
        let w0 = 6 + i * 6;
        ups.push(RttRingMeta {
            desc_addr: cb_addr + (w0 * 4) as u64,
            buf_addr: words[w0 + 1] as u64,
            size: words[w0 + 2],
        });
    }
    let mut downs = Vec::with_capacity(max_down);
    for i in 0..max_down {
        let w0 = 6 + (max_up + i) * 6;
        downs.push(RttRingMeta {
            desc_addr: cb_addr + (w0 * 4) as u64,
            buf_addr: words[w0 + 1] as u64,
            size: words[w0 + 2],
        });
    }
    Ok((ups, downs))
}

fn run_rtt_loop<M: SwdMem>(
    mem: &mut M,
    cfg: &Config,
    stop: &AtomicBool,
) -> Result<(), (i32, String)> {
    let Some((cb_addr, max_up, max_down)) =
        scan_rtt_control_block(mem, cfg.ram_addr, cfg.ram_size).map_err(|e| (5, e))?
    else {
        emit_line("RTT_NO_CB");
        return Err((
            2,
            "未在目标 SRAM 中找到 SEGGER RTT 控制块（固件未启用 RTT 或未运行）".to_string(),
        ));
    };

    let (ups, downs) =
        read_ring_descriptors(mem, cb_addr, max_up, max_down).map_err(|e| (5, e))?;

    emit_line(&format!(
        "RTT_CB addr=0x{cb_addr:08x} up={max_up} down={max_down}"
    ));

    let mut endpoints: Vec<ChannelEndpoint> = Vec::with_capacity(cfg.channels.len());
    for &(ch_idx, port) in &cfg.channels {
        if ch_idx >= max_up && ch_idx >= max_down {
            return Err((1, format!("请求的 RTT 通道 {ch_idx} 超出目标控制块范围")));
        }
        let ep = ChannelEndpoint::new(ch_idx, port)
            .map_err(|e| (1, format!("监听本地 TCP 端口 127.0.0.1:{port} 失败: {e}")))?;
        emit_line(&format!("LISTENING ch={ch_idx} port={port}"));
        endpoints.push(ep);
    }
    emit_line("READY");

    let cb_words_len = (RTT_HEADER_BYTES as usize + (max_up + max_down) * RTT_DESC_BYTES as usize) / 4;
    let mut cb_words = vec![0u32; cb_words_len];
    let mut up_buf = vec![0u8; MAX_UP_BURST_BYTES];
    let mut up_words = vec![0u32; MAX_UP_BURST_BYTES / 4 + 4];
    let mut down_chunk = Vec::<u8>::with_capacity(1024);

    let mut consecutive_swd_err = 0u32;
    let idle_sleep = Duration::from_micros(cfg.poll_us);

    while !stop.load(Ordering::Relaxed) {
        let mut any_client = false;
        for ep in &mut endpoints {
            ep.poll_accept_and_read();
            if ep.client.is_some() {
                any_client = true;
            }
        }

        if !any_client {
            thread::sleep(Duration::from_millis(2));
            continue;
        }

        // 单次 168 B 批量读一次性拿到全部 Up/Down 通道的最新 WrOff / RdOff
        if let Err(e) = mem.read_u32_bulk(cb_addr, &mut cb_words) {
            consecutive_swd_err += 1;
            if consecutive_swd_err >= 20 {
                return Err((6, format!("SWD 连续读取 RTT 控制块失败（目标掉电或探针断开）: {e}")));
            }
            thread::sleep(Duration::from_millis(2));
            continue;
        }
        consecutive_swd_err = 0;

        let mut moved_bytes = 0usize;

        for ep in &mut endpoints {
            if ep.client.is_none() {
                continue;
            }
            let ch = ep.ch_idx;

            // 1. 下行：PC -> MCU (aDown[ch])
            if !ep.tx_to_target.is_empty() && ch < downs.len() {
                let meta = downs[ch];
                if meta.buf_addr != 0 && meta.size > 1 {
                    let w0 = 6 + (max_up + ch) * 6;
                    let wr = cb_words[w0 + 3];
                    let rd = cb_words[w0 + 4];
                    let size = meta.size;
                    if wr < size && rd < size {
                        let used = if wr >= rd { wr - rd } else { size - rd + wr };
                        let free = (size - 1).saturating_sub(used) as usize;
                        let to_send = ep.tx_to_target.len().min(free).min(512);
                        if to_send > 0 {
                            down_chunk.clear();
                            for _ in 0..to_send {
                                if let Some(b) = ep.tx_to_target.pop_front() {
                                    down_chunk.push(b);
                                }
                            }
                            if mem
                                .write_down_ring_commit(
                                    meta.buf_addr,
                                    wr,
                                    size,
                                    &down_chunk,
                                    meta.desc_addr + 12,
                                )
                                .is_ok()
                            {
                                moved_bytes += to_send;
                            }
                        }
                    }
                }
            }

            // 2. 上行：MCU -> PC (aUp[ch]) — 大环流通道聚合 2 KB+ 整块 32-bit 突发直拉，吃满 USB-HS Bulk 带宽
            if ch < ups.len() {
                let meta = ups[ch];
                if meta.buf_addr != 0 && meta.size > 1 {
                    let w0 = 6 + ch * 6;
                    let wr = cb_words[w0 + 3];
                    let rd = cb_words[w0 + 4];
                    let size = meta.size;
                    if wr < size && rd < size && wr != rd {
                        let avail = if wr > rd { wr - rd } else { size - rd + wr } as usize;
                        let is_stream_ring = size >= STREAM_RING_MIN_SIZE;
                        let defer_batch = is_stream_ring
                            && avail < STREAM_BATCH_TARGET_BYTES
                            && ep.last_up_flush.elapsed() < Duration::from_millis(STREAM_MAX_DEFER_MS);
                        if !defer_batch {
                            let mut to_read = avail.min(MAX_UP_BURST_BYTES);
                            if is_stream_ring && (rd & 3) == 0 && to_read >= 4 {
                                to_read &= !3;
                            }
                            if to_read > 0 {
                                let first = to_read.min((size - rd) as usize);
                                let second = to_read - first;

                                let mut read_ok = mem
                                    .read_bytes(
                                        meta.buf_addr + rd as u64,
                                        &mut up_buf[..first],
                                        &mut up_words,
                                    )
                                    .is_ok();
                                if read_ok && second > 0 {
                                    read_ok = mem
                                        .read_bytes(
                                            meta.buf_addr,
                                            &mut up_buf[first..to_read],
                                            &mut up_words,
                                        )
                                        .is_ok();
                                }
                                if read_ok {
                                    let new_rd = (rd + to_read as u32) % size;
                                    if mem.write_word_32(meta.desc_addr + 16, new_rd).is_ok() {
                                        ep.write_to_client(&up_buf[..to_read]);
                                        ep.last_up_flush = Instant::now();
                                        moved_bytes += to_read;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        if moved_bytes == 0 {
            thread::sleep(idle_sleep);
        } else if moved_bytes < 512 {
            // 轻载（例如仅 Modbus/Log）短暂让出，兼顾 <0.2ms 延迟与低 CPU 占用
            thread::sleep(Duration::from_micros(100));
        }
    }

    Ok(())
}

fn emit_line(line: &str) {
    let mut out = io::stdout().lock();
    let _ = writeln!(out, "{line}");
    let _ = out.flush();
}

fn run() -> Result<(), (i32, String)> {
    let cfg = parse_args().map_err(|e| (1, e))?;

    #[cfg(windows)]
    let _win_timer = WinTimerGuard::enable_1ms();

    let stop = Arc::new(AtomicBool::new(false));
    spawn_stdin_eof_watcher(Arc::clone(&stop));

    let lister = Lister::new();
    let probes = lister.list_all();
    if probes.is_empty() {
        return Err((3, "未检测到可用的 SWD 调试探针 (CMSIS-DAP / ST-Link / J-Link)".to_string()));
    }

    let chosen = if let Some(ref flt) = cfg.probe_filter {
        let flt_low = flt.to_lowercase();
        probes
            .into_iter()
            .find(|p| {
                let id = format!(
                    "{:04x}:{:04x}:{}",
                    p.vendor_id,
                    p.product_id,
                    p.serial_number.as_deref().unwrap_or("")
                )
                .to_lowercase();
                id.contains(&flt_low) || p.identifier.to_lowercase().contains(&flt_low)
            })
            .ok_or_else(|| (3, format!("未找到匹配 '{flt}' 的 SWD 调试探针")))?
    } else {
        probes.into_iter().next().unwrap()
    };

    let probe_serial = chosen.serial_number.clone().unwrap_or_default();
    emit_line(&format!(
        "PROBE vid=0x{:04x} pid=0x{:04x} serial={} name={}",
        chosen.vendor_id, chosen.product_id, probe_serial, chosen.identifier
    ));

    // 优先启用流水线化 CMSIS-DAP v2 USB-HS Bulk 极速直连（实测可跑满 20 kHz 零丢包）；
    // 对 ST-Link / J-Link / CMSIS-DAP v1 自动无感回退至 probe-rs 通用 ARM SWD 引擎。
    if env::var_os("PMSM_RTT_DISABLE_TURBO").is_none() {
        match CmsisDapV2Turbo::try_open(
            chosen.vendor_id,
            chosen.product_id,
            chosen.serial_number.as_deref(),
            cfg.speed_khz,
        ) {
            Ok(Some(mut turbo)) => {
                let (psz, pcnt) = turbo.packet_info();
                emit_line(&format!(
                    "SWD_SPEED khz={} mode=cmsis-dap-v2-turbo pkt={}x{}",
                    turbo.actual_khz, psz, pcnt
                ));
                let res = run_rtt_loop(&mut turbo, &cfg, &stop);
                drop(turbo);
                if res.is_ok() {
                    emit_line("STOPPED");
                }
                return res;
            }
            Ok(None) => {}
            Err(e) => {
                // 若接口已被占用则直接返回清晰错误，不重复占用
                if e.contains("占用") {
                    return Err((4, e));
                }
            }
        }
    }

    let mut probe = chosen
        .open()
        .map_err(|e| (4, format!("无法打开调试探针（可能正被 IDE 或另一实例占用）: {e:?}")))?;

    probe
        .select_protocol(WireProtocol::Swd)
        .map_err(|e| (4, format!("选择 SWD 协议失败: {e}")))?;

    let mut speed_candidates = vec![cfg.speed_khz];
    for fallback in [16_000u32, 10_000u32, 4_000u32] {
        if fallback < cfg.speed_khz && !speed_candidates.contains(&fallback) {
            speed_candidates.push(fallback);
        }
    }
    let mut attached = false;
    let mut last_attach_err = String::new();
    let mut actual_khz = cfg.speed_khz;
    for &try_khz in &speed_candidates {
        if let Ok(set_khz) = probe.set_speed(try_khz) {
            actual_khz = set_khz;
        }
        match probe.attach_to_unspecified() {
            Ok(()) => {
                attached = true;
                break;
            }
            Err(e) => {
                last_attach_err = format!("{e}");
            }
        }
    }
    if !attached {
        return Err((4, format!("SWD 挂载目标芯片失败（请检查连线与供电）: {last_attach_err}")));
    }
    emit_line(&format!("SWD_SPEED khz={actual_khz} mode=probe-rs"));

    let mut arm = probe
        .try_into_arm_debug_interface(DefaultArmSequence::create())
        .map_err(|(_p, e)| (4, format!("初始化 ARM Debug Interface 失败: {e}")))?;

    arm.select_debug_port(DpAddress::Default)
        .map_err(|e| (4, format!("选择 ARM SWD DP 失败: {e}")))?;

    let ap = select_mem_ap(arm.as_mut()).map_err(|e| (4, e))?;
    let mem_if = arm
        .memory_interface(&ap)
        .map_err(|e| (5, format!("获取 MEM-AP 内存接口失败: {e}")))?;
    let mut mem = ProbeRsMem { inner: mem_if };

    let res = run_rtt_loop(&mut mem, &cfg, &stop);
    drop(mem);
    drop(arm);
    if res.is_ok() {
        emit_line("STOPPED");
    }
    res
}

fn main() {
    match run() {
        Ok(()) => process::exit(0),
        Err((code, msg)) => {
            emit_line(&format!("ERROR {msg}"));
            process::exit(code);
        }
    }
}
