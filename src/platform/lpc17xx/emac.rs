//! LPC1768 EMAC Ethernet MAC + DMA descriptor rings + MII management bus adapter.

use super::regs::{EmacBlock, EMAC_BASE};
use crate::hal::{EthernetDevice, HalError, HalResult};
use core::ptr::{read_volatile, write_volatile};

/// LPC1768 EMAC DMA frame descriptor entry (`RX` / `TX`).
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacDescriptor {
    /// Physical pointer to frame data buffer in AHB SRAM.
    pub packet: u32,
    /// Control word (`[10:0]=SIZE-1`, TX flags: `INT` bit 31, `LAST` bit 30, `CRC` bit 29, `PAD` bit 28).
    pub control: u32,
}

/// LPC1768 EMAC RX DMA status word entry.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacRxStatus {
    /// Status flags + received size (`[10:0]=RxSize-1`).
    pub info: u32,
    /// Hardware-computed frame hash CRC.
    pub hash_crc: u32,
}

/// LPC1768 EMAC TX DMA status word entry.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct EmacTxStatus {
    /// Transmit status flags and completion information.
    pub info: u32,
}

/// Descriptor pointers and ring sizes attached to [`Lpc17xxEmac`] for hardware DMA transfers.
#[derive(Debug, Clone, Copy)]
pub struct EmacDmaRings {
    /// Pointer to the receive descriptor array.
    pub rx_descriptors: *mut EmacDescriptor,
    /// Pointer to the receive status array.
    pub rx_statuses: *mut EmacRxStatus,
    /// Number of receive descriptors.
    pub rx_count: usize,
    /// Optional contiguous RX buffer pool base (avoids `u32` pointer truncation on 64-bit host tests).
    pub rx_pool: *mut u8,
    /// Byte stride between receive buffer entries.
    pub rx_buf_stride: usize,
    /// Pointer to the transmit descriptor array.
    pub tx_descriptors: *mut EmacDescriptor,
    /// Pointer to the transmit status array.
    pub tx_statuses: *mut EmacTxStatus,
    /// Number of transmit descriptors.
    pub tx_count: usize,
    /// Optional contiguous TX buffer pool base (avoids `u32` pointer truncation on 64-bit host tests).
    pub tx_pool: *mut u8,
    /// Byte stride between transmit buffer entries.
    pub tx_buf_stride: usize,
}

/// EMAC Ethernet transceiver implementing [`EthernetDevice`] and [`crate::phy::MiiBus`].
pub struct Lpc17xxEmac {
    raw: *mut EmacBlock,
    tx_buf: [u8; 1536],
    rx_buf: [u8; 1536],
    rx_len: usize,
    dma: Option<EmacDmaRings>,
}

impl Lpc17xxEmac {
    /// Point to LPC1768 physical `EMAC_BASE`.
    ///
    /// # Safety
    /// Must only be called on target hardware where `EMAC_BASE` exists.
    pub const unsafe fn hardware() -> Self {
        Self {
            raw: EMAC_BASE as *mut EmacBlock,
            tx_buf: [0; 1536],
            rx_buf: [0; 1536],
            rx_len: 0,
            dma: None,
        }
    }

    /// Create from raw pointer for testing.
    ///
    /// # Safety
    /// `raw` must point to a valid, aligned [`EmacBlock`].
    pub const unsafe fn from_raw(raw: *mut EmacBlock) -> Self {
        Self {
            raw,
            tx_buf: [0; 1536],
            rx_buf: [0; 1536],
            rx_len: 0,
            dma: None,
        }
    }

    /// Initialize EMAC hardware DMA descriptor rings in AHB SRAM.
    ///
    /// # Safety
    /// All pointers inside `rings` must point to valid DMA-accessible memory
    /// living for the lifetime of the [`Lpc17xxEmac`] instance, with each
    /// descriptor's `.packet` pointing to at least a 1536-byte buffer.
    pub unsafe fn init_dma_rings(&mut self, rings: EmacDmaRings) {
        if rings.rx_count == 0 || rings.tx_count == 0 {
            return;
        }
        write_volatile(&mut (*self.raw).rx_descriptor, rings.rx_descriptors as u32);
        write_volatile(&mut (*self.raw).rx_status, rings.rx_statuses as u32);
        write_volatile(
            &mut (*self.raw).rx_descriptor_number,
            (rings.rx_count - 1) as u32,
        );
        write_volatile(&mut (*self.raw).rx_consume_index, 0);

        write_volatile(&mut (*self.raw).tx_descriptor, rings.tx_descriptors as u32);
        write_volatile(&mut (*self.raw).tx_status, rings.tx_statuses as u32);
        write_volatile(
            &mut (*self.raw).tx_descriptor_number,
            (rings.tx_count - 1) as u32,
        );
        write_volatile(&mut (*self.raw).tx_produce_index, 0);
        self.dma = Some(rings);
    }

    /// Access raw transmit buffer (for tests/driver setup).
    pub fn tx_buffer(&self) -> &[u8] {
        &self.tx_buf
    }

    /// Inject an incoming frame into the internal receive buffer (for tests).
    pub fn inject_rx_frame(&mut self, frame: &[u8]) {
        let len = frame.len().min(self.rx_buf.len());
        self.rx_buf[..len].copy_from_slice(&frame[..len]);
        self.rx_len = len;
    }
}

impl EthernetDevice for Lpc17xxEmac {
    fn transmit(&mut self, packet: &[u8]) -> HalResult<()> {
        if packet.is_empty() || packet.len() > self.tx_buf.len() {
            return Err(HalError::Bus);
        }
        unsafe {
            if let Some(rings) = self.dma {
                let prod = (read_volatile(&(*self.raw).tx_produce_index) as usize) % rings.tx_count;
                let desc = &mut *rings.tx_descriptors.add(prod);
                let dst_ptr = if !rings.tx_pool.is_null() && rings.tx_buf_stride > 0 {
                    if packet.len() > rings.tx_buf_stride {
                        return Err(HalError::Bus);
                    }
                    rings.tx_pool.add(prod * rings.tx_buf_stride)
                } else {
                    desc.packet as usize as *mut u8
                };
                if !dst_ptr.is_null() {
                    let dst = core::slice::from_raw_parts_mut(dst_ptr, packet.len());
                    dst.copy_from_slice(packet);
                }
                desc.control = ((packet.len() as u32 - 1) & 0x7FF) | 0xF000_0000;
                let next_prod = (prod + 1) % rings.tx_count;
                write_volatile(&mut (*self.raw).tx_produce_index, next_prod as u32);
                return Ok(());
            }

            self.tx_buf[..packet.len()].copy_from_slice(packet);
            let prod = read_volatile(&(*self.raw).tx_produce_index);
            write_volatile(&mut (*self.raw).tx_produce_index, prod.wrapping_add(1));
        }
        Ok(())
    }

    fn receive(&mut self, buffer: &mut [u8]) -> HalResult<Option<usize>> {
        unsafe {
            if let Some(rings) = self.dma {
                let prod = (read_volatile(&(*self.raw).rx_produce_index) as usize) % rings.rx_count;
                let cons = (read_volatile(&(*self.raw).rx_consume_index) as usize) % rings.rx_count;
                if prod == cons {
                    return Ok(None);
                }
                let status = read_volatile(rings.rx_statuses.add(cons));
                let frame_len = ((status.info & 0x7FF) as usize) + 1;
                let desc = *rings.rx_descriptors.add(cons);
                let src_ptr = if !rings.rx_pool.is_null() && rings.rx_buf_stride > 0 {
                    rings.rx_pool.add(cons * rings.rx_buf_stride) as *const u8
                } else {
                    desc.packet as usize as *const u8
                };
                let copy_len = frame_len.min(buffer.len());
                if !src_ptr.is_null() && copy_len > 0 {
                    let src = core::slice::from_raw_parts(src_ptr, copy_len);
                    buffer[..copy_len].copy_from_slice(src);
                }
                let next_cons = (cons + 1) % rings.rx_count;
                write_volatile(&mut (*self.raw).rx_consume_index, next_cons as u32);
                return Ok(Some(copy_len));
            }
        }

        if self.rx_len > 0 {
            let len = self.rx_len.min(buffer.len());
            buffer[..len].copy_from_slice(&self.rx_buf[..len]);
            self.rx_len = 0;
            unsafe {
                let cons = read_volatile(&(*self.raw).rx_consume_index);
                write_volatile(&mut (*self.raw).rx_consume_index, cons.wrapping_add(1));
            }
            Ok(Some(len))
        } else {
            Ok(None)
        }
    }
}

impl crate::phy::MiiBus for Lpc17xxEmac {
    fn read_phy(&mut self, phy_addr: u8, reg_addr: u8) -> HalResult<u16> {
        unsafe {
            write_volatile(
                &mut (*self.raw).madr,
                ((phy_addr as u32 & 0x1F) << 8) | (reg_addr as u32 & 0x1F),
            );
            write_volatile(&mut (*self.raw).mcmd, 1);

            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).mind) & 1) != 0 {
                timeout -= 1;
                if timeout == 0 {
                    write_volatile(&mut (*self.raw).mcmd, 0);
                    return Err(HalError::Timeout);
                }
            }

            write_volatile(&mut (*self.raw).mcmd, 0);
            let val = read_volatile(&(*self.raw).mrdd);
            Ok((val & 0xFFFF) as u16)
        }
    }

    fn write_phy(&mut self, phy_addr: u8, reg_addr: u8, value: u16) -> HalResult<()> {
        unsafe {
            write_volatile(
                &mut (*self.raw).madr,
                ((phy_addr as u32 & 0x1F) << 8) | (reg_addr as u32 & 0x1F),
            );
            write_volatile(&mut (*self.raw).mwtd, value as u32);

            let mut timeout = 100_000;
            while (read_volatile(&(*self.raw).mind) & 1) != 0 {
                timeout -= 1;
                if timeout == 0 {
                    return Err(HalError::Timeout);
                }
            }
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn emac_transmit_and_receive() {
        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0,
            mind: 0,
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };
        emac.transmit(b"HELLO PACKET").unwrap();
        assert_eq!(&emac.tx_buffer()[..12], b"HELLO PACKET");
        assert_eq!(block.tx_produce_index, 1);

        emac.inject_rx_frame(b"INCOMING PACKET");
        let mut buf = [0u8; 64];
        let len = emac.receive(&mut buf).unwrap().unwrap();
        assert_eq!(&buf[..len], b"INCOMING PACKET");
        assert_eq!(block.rx_consume_index, 1);

        assert_eq!(emac.receive(&mut buf).unwrap(), None);
    }

    #[test]
    fn emac_mii_read_and_write() {
        use crate::phy::MiiBus;

        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0x5C90,
            mind: 0,
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };

        let val = emac.read_phy(1, 0x03).unwrap();
        assert_eq!(val, 0x5C90);
        assert_eq!(block.madr, (1 << 8) | 0x03);
        assert_eq!(block.mcmd, 0);

        emac.write_phy(1, 0x00, 0x1200).unwrap();
        assert_eq!(block.madr, 1 << 8);
        assert_eq!(block.mwtd, 0x1200);
    }

    #[test]
    fn emac_dma_ring_transmit_and_receive() {
        let mut block = EmacBlock {
            mac1: 0,
            mac2: 0,
            ipgt: 0,
            ipgr: 0,
            clrt: 0,
            maxf: 0,
            supp: 0,
            test: 0,
            mcfg: 0,
            mcmd: 0,
            madr: 0,
            mwtd: 0,
            mrdd: 0,
            mind: 0,
            _pad0: [0; 2],
            command: 0,
            status: 0,
            rx_descriptor: 0,
            rx_status: 0,
            rx_descriptor_number: 0,
            rx_produce_index: 0,
            rx_consume_index: 0,
            tx_descriptor: 0,
            tx_status: 0,
            tx_descriptor_number: 0,
            tx_produce_index: 0,
            tx_consume_index: 0,
        };

        let mut tx_bufs = [[0u8; 64]; 2];
        let mut rx_bufs = [[0u8; 64]; 2];
        let mut tx_descs = [
            EmacDescriptor {
                packet: tx_bufs[0].as_mut_ptr() as u32,
                control: 0,
            },
            EmacDescriptor {
                packet: tx_bufs[1].as_mut_ptr() as u32,
                control: 0,
            },
        ];
        let mut rx_descs = [
            EmacDescriptor {
                packet: rx_bufs[0].as_mut_ptr() as u32,
                control: 63,
            },
            EmacDescriptor {
                packet: rx_bufs[1].as_mut_ptr() as u32,
                control: 63,
            },
        ];
        let mut tx_stats = [EmacTxStatus::default(); 2];
        let mut rx_stats = [EmacRxStatus::default(); 2];

        let mut emac = unsafe { Lpc17xxEmac::from_raw(&mut block) };
        unsafe {
            emac.init_dma_rings(EmacDmaRings {
                rx_descriptors: rx_descs.as_mut_ptr(),
                rx_statuses: rx_stats.as_mut_ptr(),
                rx_count: 2,
                rx_pool: rx_bufs.as_mut_ptr() as *mut u8,
                rx_buf_stride: 64,
                tx_descriptors: tx_descs.as_mut_ptr(),
                tx_statuses: tx_stats.as_mut_ptr(),
                tx_count: 2,
                tx_pool: tx_bufs.as_mut_ptr() as *mut u8,
                tx_buf_stride: 64,
            });
        }

        emac.transmit(b"DMA_TX").unwrap();
        assert_eq!(&tx_bufs[0][..6], b"DMA_TX");
        assert_eq!(block.tx_produce_index, 1);

        rx_bufs[0][..6].copy_from_slice(b"DMA_RX");
        unsafe {
            write_volatile(&mut rx_stats[0].info, 5);
            write_volatile(&mut block.rx_produce_index, 1);
        }

        let mut out = [0u8; 32];
        let len = emac.receive(&mut out).unwrap().expect("rx frame");
        assert_eq!(&out[..len], b"DMA_RX");
        assert_eq!(block.rx_consume_index, 1);
        assert_eq!(emac.receive(&mut out).unwrap(), None);
    }
}
