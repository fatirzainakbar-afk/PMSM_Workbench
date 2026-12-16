//! 高速流水线化 CMSIS-DAP v2 (USB-HS Bulk) ARM SWD 内存直读引擎
//!
//! 相比单包同步轮询：
//! 1. 持有持久化 `nusb` Bulk OUT/IN 端点，零 per-packet 端点开关开销；
//! 2. 充分利用探针固件 `packet_count`（如 DAPLink = 4）在 USB 总线上流水线并排压入多包；
//! 3. 严格遵守 ARM ADIv5 10-bit (1 KB) TAR 自动递增边界，并将每 1 KB 页首余数词（如 256 = 4 + 126 + 126 中的 4 词）
//!    与 `WRITE TAR` 融合在单个 `DAP_Transfer` 包内，彻底消除 16 B 尾包往返；
//! 4. 仅适用于 CMSIS-DAP v2 Bulk 探针；ST-Link / J-Link / CMSIS-DAP v1 自动无感回退至 `probe-rs` 通用引擎。

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use nusb::descriptors::TransferType;
use nusb::transfer::{Buffer, Bulk, Direction, In, Out};
use nusb::{Endpoint, Interface, MaybeFuture};

const USB_CLASS_VENDOR: u8 = 0xFF;
const USB_SUBCLASS_ZERO: u8 = 0x00;

const CMD_INFO: u8 = 0x00;
const CMD_CONNECT: u8 = 0x02;
const CMD_DISCONNECT: u8 = 0x03;
const CMD_TRANSFER_CFG: u8 = 0x04;
const CMD_TRANSFER: u8 = 0x05;
const CMD_TRANSFER_BLOCK: u8 = 0x06;
const CMD_SWJ_CLOCK: u8 = 0x11;
const CMD_SWJ_SEQUENCE: u8 = 0x12;
const CMD_SWD_CFG: u8 = 0x13;

const INFO_PACKET_COUNT: u8 = 0xFE;
const INFO_PACKET_SIZE: u8 = 0xFF;

// DAP_Transfer / DAP_TransferBlock 请求字节 (bit0=APnDP, bit1=RnW, bit2=A2, bit3=A3)
const REQ_DP_W_ABORT: u8 = 0x00;
const REQ_DP_R_IDCODE: u8 = 0x02;
const REQ_DP_W_CTRLSTAT: u8 = 0x04;
const REQ_DP_R_CTRLSTAT: u8 = 0x06;
const REQ_DP_W_SELECT: u8 = 0x08;
const REQ_AP_W_CSW: u8 = 0x01;
const REQ_AP_R_CSW: u8 = 0x03;
const REQ_AP_W_TAR: u8 = 0x05;
const REQ_AP_W_DRW: u8 = 0x0D;
const REQ_AP_R_DRW: u8 = 0x0F; // 亦用于 AP Bank 0xF 的 IDR (0xFC)

const TAR_PAGE_BYTES: u64 = 0x400; // 严格遵守 ARM ADIv5 10-bit 1 KB 边界
const USB_TIMEOUT: Duration = Duration::from_millis(800);

pub struct CmsisDapV2Turbo {
    _interface: Interface,
    ep_out: Endpoint<Bulk, Out>,
    ep_in: Endpoint<Bulk, In>,
    in_buf_len: usize,
    packet_size: usize,
    packet_count: usize,
    max_block_words: usize,
    ap_idx: u8,
    csw_u32: u32,
    csw_u8: u32,
    cur_csw: u32,
    pub actual_khz: u32,
}

enum ReadOp {
    /// 单个 `DAP_Transfer`：`WRITE TAR` + 紧随 `count` 次 `READ DRW`（0..=12 词）
    TarAndReads {
        addr: u32,
        count: usize,
        out_off: usize,
    },
    /// 单个 `DAP_TransferBlock`：连续 `count` 次 `READ DRW`（最多 `max_block_words` 词）
    BlockRead {
        count: usize,
        out_off: usize,
    },
}

fn is_cmsis_dap_str(s: &str) -> bool {
    let low = s.to_lowercase();
    low.contains("cmsis-dap") || low.contains("daplink")
}

impl CmsisDapV2Turbo {
    /// 尝试以 CMSIS-DAP v2 Bulk 模式打开指定探针并完成 SWD + AHB-AP 初始化。
    /// 若该探针不具备 CMSIS-DAP v2 接口返回 `Ok(None)`，由调用方无缝回退至 `probe-rs`。
    pub fn try_open(
        vid: u16,
        pid: u16,
        serial: Option<&str>,
        speed_khz: u32,
    ) -> Result<Option<Self>, String> {
        let devices = match nusb::list_devices().wait() {
            Ok(d) => d,
            Err(_) => return Ok(None),
        };

        let mut matched_info = None;
        for info in devices {
            if info.vendor_id() != vid || info.product_id() != pid {
                continue;
            }
            if let Some(want_sn) = serial {
                if !want_sn.is_empty() && info.serial_number() != Some(want_sn) {
                    continue;
                }
            }
            matched_info = Some(info);
            break;
        }
        let Some(dev_info) = matched_info else {
            return Ok(None);
        };

        let prod_match = is_cmsis_dap_str(dev_info.product_string().unwrap_or(""));
        let Ok(dev) = dev_info.open().wait() else {
            return Ok(None);
        };
        let Ok(cfg) = dev.active_configuration() else {
            return Ok(None);
        };

        // 优先匹配接口字符串含 "CMSIS-DAP" 的 Vendor Bulk 接口，其次兼容纯描述匹配
        let mut chosen_if: Option<(u8, u8, u8, usize)> = None;
        for iface in cfg.interfaces() {
            let iface_num = iface.interface_number();
            let iface_str_match = dev_info
                .interfaces()
                .find(|i| i.interface_number() == iface_num)
                .and_then(|i| i.interface_string())
                .map(is_cmsis_dap_str)
                .unwrap_or(false);

            for alt in iface.alt_settings() {
                if alt.class() != USB_CLASS_VENDOR || alt.subclass() != USB_SUBCLASS_ZERO {
                    continue;
                }
                let n_ep = alt.num_endpoints();
                if !(2..=3).contains(&n_ep) {
                    continue;
                }
                let eps: Vec<_> = alt.endpoints().collect();
                if eps[0].transfer_type() != TransferType::Bulk
                    || eps[0].direction() != Direction::Out
                    || eps[1].transfer_type() != TransferType::Bulk
                    || eps[1].direction() != Direction::In
                {
                    continue;
                }
                if iface_str_match {
                    chosen_if = Some((
                        iface_num,
                        eps[0].address(),
                        eps[1].address(),
                        eps[1].max_packet_size(),
                    ));
                    break;
                } else if prod_match && chosen_if.is_none() {
                    chosen_if = Some((
                        iface_num,
                        eps[0].address(),
                        eps[1].address(),
                        eps[1].max_packet_size(),
                    ));
                }
            }
            if chosen_if.is_some() && iface_str_match {
                break;
            }
        }

        let Some((iface_num, out_addr, in_addr, ep_in_mps)) = chosen_if else {
            return Ok(None);
        };

        let interface = dev
            .claim_interface(iface_num)
            .wait()
            .map_err(|e| format!("无法独占 CMSIS-DAP v2 接口（可能正被 IDE 或另一实例占用）: {e}"))?;

        let ep_out = interface
            .endpoint::<Bulk, Out>(out_addr)
            .map_err(|e| format!("打开 Bulk OUT 端点失败: {e}"))?;
        let ep_in = interface
            .endpoint::<Bulk, In>(in_addr)
            .map_err(|e| format!("打开 Bulk IN 端点失败: {e}"))?;

        let mut dap = Self {
            _interface: interface,
            ep_out,
            ep_in,
            in_buf_len: ep_in_mps.max(512),
            packet_size: 512,
            packet_count: 1,
            max_block_words: 126,
            ap_idx: 0,
            csw_u32: 0,
            csw_u8: 0,
            cur_csw: 0,
            actual_khz: speed_khz,
        };

        dap.drain_stale();
        dap.init_dap_and_swd(speed_khz)?;
        Ok(Some(dap))
    }

    fn drain_stale(&mut self) {
        for _ in 0..4 {
            self.ep_in.submit(Buffer::new(self.in_buf_len));
            match self.ep_in.wait_next_complete(Duration::from_millis(8)) {
                Some(c) if c.status.is_ok() && c.actual_len > 0 => continue,
                Some(_) => break,
                None => {
                    self.ep_in.cancel_all();
                    let _ = self.ep_in.wait_next_complete(Duration::from_millis(50));
                    break;
                }
            }
        }
    }

    fn xfer_sync(&mut self, cmd: &[u8]) -> Result<Vec<u8>, String> {
        let mut out_buf = Buffer::new(cmd.len());
        out_buf.extend_from_slice(cmd);
        self.ep_out.submit(out_buf);
        self.ep_in.submit(Buffer::new(self.in_buf_len));

        let out_c = match self.ep_out.wait_next_complete(USB_TIMEOUT) {
            Some(c) => c,
            None => {
                self.ep_out.cancel_all();
                self.ep_in.cancel_all();
                let _ = self.ep_out.wait_next_complete(Duration::from_millis(100));
                let _ = self.ep_in.wait_next_complete(Duration::from_millis(100));
                return Err("CMSIS-DAP v2 USB Bulk OUT 超时".to_string());
            }
        };
        if let Err(e) = out_c.status {
            self.ep_in.cancel_all();
            let _ = self.ep_in.wait_next_complete(Duration::from_millis(100));
            return Err(format!("CMSIS-DAP v2 USB Bulk OUT 错误: {e}"));
        }

        let in_c = match self.ep_in.wait_next_complete(USB_TIMEOUT) {
            Some(c) => c,
            None => {
                self.ep_in.cancel_all();
                let _ = self.ep_in.wait_next_complete(Duration::from_millis(100));
                return Err("CMSIS-DAP v2 USB Bulk IN 超时".to_string());
            }
        };
        in_c.status
            .map_err(|e| format!("CMSIS-DAP v2 USB Bulk IN 错误: {e}"))?;

        let data = in_c.buffer[..in_c.actual_len].to_vec();
        if data.is_empty() || data[0] != cmd[0] {
            return Err(format!(
                "CMSIS-DAP v2 应答命令字不匹配 (期望 0x{:02x}, 实收 {:?})",
                cmd[0],
                data.first()
            ));
        }
        Ok(data)
    }

    fn dap_info(&mut self, id: u8) -> Result<Vec<u8>, String> {
        let resp = self.xfer_sync(&[CMD_INFO, id])?;
        if resp.len() < 2 {
            return Err("DAP_Info 应答过短".to_string());
        }
        let len = resp[1] as usize;
        if resp.len() < 2 + len {
            return Err("DAP_Info 载荷截断".to_string());
        }
        Ok(resp[2..2 + len].to_vec())
    }

    fn swj_sequence(&mut self, bits: u8, bytes: &[u8]) -> Result<(), String> {
        let mut cmd = Vec::with_capacity(2 + bytes.len());
        cmd.push(CMD_SWJ_SEQUENCE);
        cmd.push(bits);
        cmd.extend_from_slice(bytes);
        let resp = self.xfer_sync(&cmd)?;
        if resp.get(1).copied() != Some(0) {
            return Err("DAP_SWJ_Sequence 返回错误".to_string());
        }
        Ok(())
    }

    fn dap_transfer_raw(&mut self, ops: &[(u8, Option<u32>)]) -> Result<Vec<u32>, String> {
        let mut cmd = Vec::with_capacity(3 + ops.len() * 5);
        cmd.push(CMD_TRANSFER);
        cmd.push(0); // DAP Index (SWD 忽略)
        cmd.push(ops.len() as u8);
        let mut read_cnt = 0usize;
        for &(req, val) in ops {
            cmd.push(req);
            if let Some(v) = val {
                cmd.extend_from_slice(&v.to_le_bytes());
            } else {
                read_cnt += 1;
            }
        }
        let resp = self.xfer_sync(&cmd)?;
        if resp.len() < 3 {
            return Err("DAP_Transfer 应答过短".to_string());
        }
        let ack = resp[2];
        if ack != 1 {
            return Err(format!("SWD DAP_Transfer 失败 (count={}, ack=0x{ack:02x})", resp[1]));
        }
        if resp.len() < 3 + read_cnt * 4 {
            return Err("DAP_Transfer 读数据截断".to_string());
        }
        let mut out = Vec::with_capacity(read_cnt);
        for i in 0..read_cnt {
            let off = 3 + i * 4;
            out.push(u32::from_le_bytes(resp[off..off + 4].try_into().unwrap()));
        }
        Ok(out)
    }

    fn clear_sticky_errors(&mut self) {
        let _ = self.dap_transfer_raw(&[(REQ_DP_W_ABORT, Some(0x1E))]);
    }

    fn init_dap_and_swd(&mut self, speed_khz: u32) -> Result<(), String> {
        if let Ok(ps) = self.dap_info(INFO_PACKET_SIZE) {
            if ps.len() == 2 {
                let sz = u16::from_le_bytes([ps[0], ps[1]]) as usize;
                if sz >= 64 {
                    self.packet_size = sz.min(1024);
                }
            }
        }
        if let Ok(pc) = self.dap_info(INFO_PACKET_COUNT) {
            if pc.len() == 1 && pc[0] >= 1 {
                self.packet_count = (pc[0] as usize).clamp(1, 4);
            }
        }
        let mps = self.ep_in.max_packet_size().max(64);
        self.in_buf_len = self.packet_size.div_ceil(mps) * mps;
        // 保留 6 B 头部余量以兼容不同 CMSIS-DAP 固件对 TransferBlock 的上限检查
        self.max_block_words = ((self.packet_size.saturating_sub(6)) / 4).clamp(14, 126);

        // 连接 SWD 端口
        let resp = self.xfer_sync(&[CMD_CONNECT, 0x01])?;
        if resp.get(1).copied() != Some(0x01) {
            return Err("CMSIS-DAP v2 切换 SWD 端口失败".to_string());
        }

        // 配置传输重试与 SWD 时序
        let wait_retry: u16 = 80;
        let _ = self.xfer_sync(&[
            CMD_TRANSFER_CFG,
            0x00,
            (wait_retry & 0xFF) as u8,
            (wait_retry >> 8) as u8,
            0x00,
            0x00,
        ])?;
        let _ = self.xfer_sync(&[CMD_SWD_CFG, 0x00])?;

        // 自适应 SWD 频率连接与 DP IDCODE 双读握手（若长杜邦线高速失步自动降速）
        let mut speeds = vec![speed_khz];
        for fb in [16_000u32, 10_000u32, 4_000u32] {
            if fb < speed_khz && !speeds.contains(&fb) {
                speeds.push(fb);
            }
        }
        let mut attached = false;
        let mut last_err = String::new();
        for &khz in &speeds {
            let hz = khz.saturating_mul(1000);
            let mut clk_cmd = [0u8; 5];
            clk_cmd[0] = CMD_SWJ_CLOCK;
            clk_cmd[1..5].copy_from_slice(&hz.to_le_bytes());
            if self.xfer_sync(&clk_cmd).is_err() {
                continue;
            }
            // 标准 JTAG-to-SWD 切换 + 复位序列
            if self.swj_sequence(51, &[0xFF; 7]).is_err()
                || self.swj_sequence(16, &[0x9E, 0xE7]).is_err()
                || self.swj_sequence(51, &[0xFF; 7]).is_err()
                || self.swj_sequence(8, &[0x00]).is_err()
            {
                continue;
            }
            match self.dap_transfer_raw(&[(REQ_DP_R_IDCODE, None), (REQ_DP_R_IDCODE, None)]) {
                Ok(words)
                    if words.len() == 2
                        && words[0] == words[1]
                        && words[0] != 0
                        && words[0] != 0xFFFF_FFFF
                        && (words[0] & 1) == 1 =>
                {
                    self.actual_khz = khz;
                    attached = true;
                    break;
                }
                Ok(_) => last_err = "DP IDCODE 双读校验不一致".to_string(),
                Err(e) => last_err = e,
            }
        }
        if !attached {
            return Err(format!("SWD 挂载目标芯片失败（请检查连线与供电）: {last_err}"));
        }

        // 清错误标志并上电 Debug/System 电源域（不 halt、不 reset）
        self.clear_sticky_errors();
        self.dap_transfer_raw(&[
            (REQ_DP_W_SELECT, Some(0x0000_0000)),
            (REQ_DP_W_CTRLSTAT, Some(0x5000_0000)),
        ])?;
        let deadline = Instant::now() + Duration::from_millis(200);
        loop {
            let st = self.dap_transfer_raw(&[(REQ_DP_R_CTRLSTAT, None)])?[0];
            if (st & 0xA000_0000) == 0xA000_0000 {
                break;
            }
            if Instant::now() >= deadline {
                return Err(format!("ARM DP 调试域上电超时 (CTRL/STAT=0x{st:08x})"));
            }
        }

        // 遍历 ADIv5 AP#0..AP#7，通过 IDR 精确识别系统总线 AHB/AXI MEM-AP
        let mut chosen_ap: Option<u8> = None;
        let mut fallback_ap: Option<u8> = None;
        for ap_idx in 0u8..8u8 {
            let sel = ((ap_idx as u32) << 24) | 0x0000_00F0;
            let Ok(words) = self.dap_transfer_raw(&[
                (REQ_DP_W_SELECT, Some(sel)),
                (REQ_AP_R_DRW, None), // Bank 0xF offset 0xC == IDR (0xFC)
            ]) else {
                self.clear_sticky_errors();
                continue;
            };
            let idr = words[0];
            if idr == 0 {
                continue;
            }
            let ap_class = (idr >> 13) & 0x0F;
            let ap_type = idr & 0x0F;
            if ap_class != 0x8 {
                continue;
            }
            // AHB3(1) / AXI3_4(4) / AHB5(5) / AXI5(7) / AHB5_HPROT(8)
            if matches!(ap_type, 0x1 | 0x4 | 0x5 | 0x7 | 0x8) {
                chosen_ap = Some(ap_idx);
                break;
            }
            if fallback_ap.is_none() {
                fallback_ap = Some(ap_idx);
            }
        }
        let ap_idx = chosen_ap
            .or(fallback_ap)
            .ok_or_else(|| "未在目标 ARM DP 上找到可用的系统总线 MEM-AP (AHB/AXI-AP)".to_string())?;
        self.ap_idx = ap_idx;

        // 切回选中 AP 的 Bank 0，读取并初始化 CSW（U32 + Single AutoInc）
        let sel0 = (ap_idx as u32) << 24;
        let orig_csw = self.dap_transfer_raw(&[
            (REQ_DP_W_SELECT, Some(sel0)),
            (REQ_AP_R_CSW, None),
        ])?[0];
        let spiden = ((orig_csw >> 23) & 1) != 0;
        let hnonsec = u32::from(!spiden) << 30;
        let base_csw = (orig_csw & 0x00FF_FF08)
            | (1 << 31) // DbgSwEnable
            | hnonsec   // HNONSEC = !SPIDEN
            | (1 << 29) // MasterType
            | (1 << 27) // Cacheable
            | (1 << 25) // Privileged
            | (1 << 24) // Data
            | (1 << 4); // AddrInc = Single
        self.csw_u32 = base_csw | 0b010;
        self.csw_u8 = base_csw | 0b000;
        self.dap_transfer_raw(&[(REQ_AP_W_CSW, Some(self.csw_u32))])?;
        self.cur_csw = self.csw_u32;
        Ok(())
    }

    fn ensure_csw(&mut self, target_csw: u32) -> Result<(), String> {
        if self.cur_csw != target_csw {
            self.dap_transfer_raw(&[(REQ_AP_W_CSW, Some(target_csw))])?;
            self.cur_csw = target_csw;
        }
        Ok(())
    }

    /// 流水线高速批量 32-bit 读（严格遵守 1 KB TAR 边界，支持最多 `packet_count` 包并发在途）。
    pub fn read_u32_bulk(&mut self, start_addr: u64, out: &mut [u32]) -> Result<(), String> {
        if out.is_empty() {
            return Ok(());
        }
        if (start_addr & 3) != 0 {
            return Err(format!("read_u32_bulk 非 4 字节对齐地址: 0x{start_addr:08x}"));
        }
        self.ensure_csw(self.csw_u32)?;

        let max_bw = self.max_block_words;
        let max_xfer_reads = ((self.packet_size.saturating_sub(8)) / 4).min(120);
        let mut plan: Vec<ReadOp> = Vec::with_capacity((out.len() / max_bw) + 8);
        let mut addr = start_addr;
        let mut off = 0usize;
        let total = out.len();

        while off < total {
            let to_page_end = (((addr + 1).next_multiple_of(TAR_PAGE_BYTES) - addr) / 4) as usize;
            let seg = (total - off).min(to_page_end);

            if seg <= max_xfer_reads {
                // 单包融合 WRITE TAR + 最多 120 词 READ DRW（如 42 词 RTT 控制块仅需 1 次 USB 往返）
                plan.push(ReadOp::TarAndReads {
                    addr: addr as u32,
                    count: seg,
                    out_off: off,
                });
            } else {
                let rem = seg % max_bw;
                let head = if rem <= max_xfer_reads { rem } else { 0 };
                plan.push(ReadOp::TarAndReads {
                    addr: addr as u32,
                    count: head,
                    out_off: off,
                });
                let mut cur = off + head;
                let seg_end = off + seg;
                while cur < seg_end {
                    let chunk = (seg_end - cur).min(max_bw);
                    plan.push(ReadOp::BlockRead {
                        count: chunk,
                        out_off: cur,
                    });
                    cur += chunk;
                }
            }

            addr += (seg * 4) as u64;
            off += seg;
        }

        // 流水线提交：保持最多 window = packet_count (<=4) 个包在 USB 总线与探针 FIFO 中并行
        let window = self.packet_count.clamp(1, 4);
        let mut inflight: VecDeque<&ReadOp> = VecDeque::with_capacity(window);
        let mut next_idx = 0usize;
        let mut first_err: Option<String> = None;

        while next_idx < plan.len() || !inflight.is_empty() {
            while first_err.is_none() && inflight.len() < window && next_idx < plan.len() {
                let op = &plan[next_idx];
                let mut out_buf = Buffer::new(self.packet_size);
                match *op {
                    ReadOp::TarAndReads {
                        addr: tar_addr,
                        count,
                        ..
                    } => {
                        let mut hdr = [0u8; 8];
                        hdr[0] = CMD_TRANSFER;
                        hdr[1] = 0;
                        hdr[2] = (1 + count) as u8;
                        hdr[3] = REQ_AP_W_TAR;
                        hdr[4..8].copy_from_slice(&tar_addr.to_le_bytes());
                        out_buf.extend_from_slice(&hdr);
                        if count > 0 {
                            let reads = [REQ_AP_R_DRW; 120];
                            out_buf.extend_from_slice(&reads[..count]);
                        }
                    }
                    ReadOp::BlockRead { count, .. } => {
                        let cnt = count as u16;
                        out_buf.extend_from_slice(&[
                            CMD_TRANSFER_BLOCK,
                            0,
                            (cnt & 0xFF) as u8,
                            (cnt >> 8) as u8,
                            REQ_AP_R_DRW,
                        ]);
                    }
                }
                self.ep_out.submit(out_buf);
                self.ep_in.submit(Buffer::new(self.in_buf_len));
                inflight.push_back(op);
                next_idx += 1;
            }

            let Some(op) = inflight.pop_front() else {
                break;
            };
            let out_c = match self.ep_out.wait_next_complete(USB_TIMEOUT) {
                Some(c) => c,
                None => {
                    self.ep_out.cancel_all();
                    self.ep_in.cancel_all();
                    self.drain_cancelled(inflight.len(), inflight.len() + 1);
                    return Err("CMSIS-DAP v2 流水线 Bulk OUT 超时".to_string());
                }
            };
            let in_c = match self.ep_in.wait_next_complete(USB_TIMEOUT) {
                Some(c) => c,
                None => {
                    self.ep_out.cancel_all();
                    self.ep_in.cancel_all();
                    self.drain_cancelled(inflight.len(), inflight.len());
                    return Err("CMSIS-DAP v2 流水线 Bulk IN 超时".to_string());
                }
            };

            if first_err.is_some() {
                continue;
            }
            if let Err(e) = out_c.status {
                first_err = Some(format!("USB Bulk OUT 错误: {e}"));
                continue;
            }
            if let Err(e) = in_c.status {
                first_err = Some(format!("USB Bulk IN 错误: {e}"));
                continue;
            }

            let data = &in_c.buffer[..in_c.actual_len];
            match *op {
                ReadOp::TarAndReads { count, out_off, .. } => {
                    if data.len() < 3 + count * 4 || data[0] != CMD_TRANSFER || data[2] != 1 {
                        first_err = Some(format!(
                            "SWD 融合 TAR+READ 失败 (ack=0x{:02x}, len={})",
                            data.get(2).copied().unwrap_or(0),
                            data.len()
                        ));
                        continue;
                    }
                    for i in 0..count {
                        let p = 3 + i * 4;
                        out[out_off + i] = u32::from_le_bytes(data[p..p + 4].try_into().unwrap());
                    }
                }
                ReadOp::BlockRead { count, out_off } => {
                    if data.len() < 4 + count * 4 || data[0] != CMD_TRANSFER_BLOCK || data[3] != 1 {
                        first_err = Some(format!(
                            "SWD TransferBlock 失败 (ack=0x{:02x}, len={})",
                            data.get(3).copied().unwrap_or(0),
                            data.len()
                        ));
                        continue;
                    }
                    for i in 0..count {
                        let p = 4 + i * 4;
                        out[out_off + i] = u32::from_le_bytes(data[p..p + 4].try_into().unwrap());
                    }
                }
            }
        }

        if let Some(err) = first_err {
            self.clear_sticky_errors();
            return Err(err);
        }
        Ok(())
    }

    fn drain_cancelled(&mut self, rem_out: usize, rem_in: usize) {
        for _ in 0..rem_out {
            let _ = self.ep_out.wait_next_complete(Duration::from_millis(80));
        }
        for _ in 0..rem_in {
            let _ = self.ep_in.wait_next_complete(Duration::from_millis(80));
        }
    }

    /// 任意地址/任意长度字节读（自动向下对齐至 4 字节字，全程保持 CSW=U32 走流水线快速路径）。
    pub fn read_bytes(&mut self, addr: u64, dst: &mut [u8], scratch: &mut [u32]) -> Result<(), String> {
        if dst.is_empty() {
            return Ok(());
        }
        let aligned_start = addr & !3;
        let head_skip = (addr - aligned_start) as usize;
        let aligned_end = (addr + dst.len() as u64 + 3) & !3;
        let total_words = ((aligned_end - aligned_start) / 4) as usize;

        if total_words <= scratch.len() {
            self.read_u32_bulk(aligned_start, &mut scratch[..total_words])?;
            for (i, b) in dst.iter_mut().enumerate() {
                let abs = head_skip + i;
                *b = ((scratch[abs / 4] >> ((abs & 3) * 8)) & 0xFF) as u8;
            }
            return Ok(());
        }

        let mut tmp = vec![0u32; total_words];
        self.read_u32_bulk(aligned_start, &mut tmp)?;
        for (i, b) in dst.iter_mut().enumerate() {
            let abs = head_skip + i;
            *b = ((tmp[abs / 4] >> ((abs & 3) * 8)) & 0xFF) as u8;
        }
        Ok(())
    }

    pub fn write_word_32(&mut self, addr: u64, val: u32) -> Result<(), String> {
        self.ensure_csw(self.csw_u32)?;
        self.dap_transfer_raw(&[
            (REQ_AP_W_TAR, Some(addr as u32)),
            (REQ_AP_W_DRW, Some(val)),
        ])?;
        Ok(())
    }

    /// 无竞态逐字节写入（用于主机向 MCU 下行环 `aDown[ch]` 写 Modbus 请求或身份查询）。
    pub fn write_bytes(&mut self, start_addr: u64, data: &[u8]) -> Result<(), String> {
        if data.is_empty() {
            return Ok(());
        }
        self.ensure_csw(self.csw_u8)?;

        let mut addr = start_addr;
        let mut off = 0usize;
        // 每个 DAP_Transfer 写操作占 5 B (req+u32)，1 包可装 (packet_size - 3) / 5 个操作
        let max_writes_per_pkt = ((self.packet_size.saturating_sub(8)) / 5).clamp(8, 96);

        while off < data.len() {
            let to_page_end = ((addr + 1).next_multiple_of(TAR_PAGE_BYTES) - addr) as usize;
            let seg = (data.len() - off).min(to_page_end).min(max_writes_per_pkt);
            let mut ops: Vec<(u8, Option<u32>)> = Vec::with_capacity(1 + seg);
            ops.push((REQ_AP_W_TAR, Some(addr as u32)));
            for &b in &data[off..off + seg] {
                // 在所有 4 个字节通道复制 b，天然满足 ADIv5 Byte-Lane 规则
                ops.push((REQ_AP_W_DRW, Some((b as u32) * 0x0101_0101)));
            }
            self.dap_transfer_raw(&ops)?;
            addr += seg as u64;
            off += seg;
        }
        Ok(())
    }

    /// 4 合 1 单包融合下行写提交：将 `CSW=U8 + TAR + 字节载荷(含回绕/1KB页拆段) + CSW=U32 + TAR(WrOff) + new_wr`
    /// 打包进单个 `DAP_Transfer` USB 包（<=90 B 请求如 Modbus RTU / `?PMSM:ID\n` 仅耗时 ~0.3 ms，零干扰 20 kHz DATA）。
    pub fn write_down_ring_commit(
        &mut self,
        buf_addr: u64,
        wr: u32,
        size: u32,
        data: &[u8],
        wr_off_addr: u64,
    ) -> Result<(), String> {
        if data.is_empty() {
            return Ok(());
        }
        let first = data.len().min((size - wr) as usize);
        let new_wr = (wr + data.len() as u32) % size;

        // 收集所有严格遵守 1 KB TAR 边界的子段（通常仅 1 段，回绕或跨页时 2..3 段）
        let mut segs: Vec<(u64, &[u8])> = Vec::with_capacity(4);
        let regions: [(u64, &[u8]); 2] = [
            (buf_addr + wr as u64, &data[..first]),
            (buf_addr, &data[first..]),
        ];
        for (mut addr, slice) in regions {
            let mut off = 0usize;
            while off < slice.len() {
                let to_page_end = ((addr + 1).next_multiple_of(TAR_PAGE_BYTES) - addr) as usize;
                let n = (slice.len() - off).min(to_page_end);
                segs.push((addr, &slice[off..off + n]));
                addr += n as u64;
                off += n;
            }
        }

        let need_csw_u8 = self.cur_csw != self.csw_u8;
        let total_ops = usize::from(need_csw_u8) + segs.len() + data.len() + 3;
        if total_ops <= 255 && 3 + total_ops * 5 <= self.packet_size {
            let mut ops: Vec<(u8, Option<u32>)> = Vec::with_capacity(total_ops);
            if need_csw_u8 {
                ops.push((REQ_AP_W_CSW, Some(self.csw_u8)));
            }
            for (addr, slice) in segs {
                ops.push((REQ_AP_W_TAR, Some(addr as u32)));
                for &b in slice {
                    ops.push((REQ_AP_W_DRW, Some((b as u32) * 0x0101_0101)));
                }
            }
            ops.push((REQ_AP_W_CSW, Some(self.csw_u32)));
            ops.push((REQ_AP_W_TAR, Some(wr_off_addr as u32)));
            ops.push((REQ_AP_W_DRW, Some(new_wr)));

            match self.dap_transfer_raw(&ops) {
                Ok(_) => {
                    self.cur_csw = self.csw_u32;
                    return Ok(());
                }
                Err(e) => {
                    // 异常中断位置未知，失效本地 CSW 缓存以便下次自动重写
                    self.cur_csw = 0;
                    self.clear_sticky_errors();
                    return Err(e);
                }
            }
        }

        // 超长下行载荷（>90 B）走标准多包回退路径
        self.write_bytes(buf_addr + wr as u64, &data[..first])?;
        if first < data.len() {
            self.write_bytes(buf_addr, &data[first..])?;
        }
        self.write_word_32(wr_off_addr, new_wr)
    }

    pub fn packet_info(&self) -> (usize, usize) {
        (self.packet_size, self.packet_count)
    }
}

impl Drop for CmsisDapV2Turbo {
    fn drop(&mut self) {
        let _ = self.xfer_sync(&[CMD_DISCONNECT]);
    }
}
