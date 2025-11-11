/*-
 * SPDX-License-Identifier: BSD-2-Clause
 *
 * Copyright (c) 2025 Ayrton Muñoz
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE AUTHOR AND CONTRIBUTORS ``AS IS'' AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE AUTHOR OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS
 * OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY
 * OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 */

use crate::{VtSoundDriver, VtSoundSoftc};
use crate::virtio_defs::{
    VtSoundDirection, VtSoundPcmFormat, VtSoundPcmHdr, VtSoundPcmInfo, VtSoundPcmRate,
    VtSoundPcmReq, VtSoundPcmSetParams, VtSoundPcmStatus, VtSoundPcmXfer, VtSoundStatus,
};
use kpi::bindings::{PWAIT, kobj, kobj_t, pcmchan_caps};
use kpi::boxed::Box;
use kpi::collections::{LocalSgList, SgContext, SgList};
use kpi::ffi::{Ptr, Softc};
use kpi::intr::Channel;
use kpi::kobj::KobjLayout;
use kpi::prelude::*;
use kpi::sync::OnceInit;
use kpi::sync::arc::{Arc, InnerArc};
use kpi::sync::mtx::Mutex;
use kpi::vec::Vec;
use kpi::{define_class, define_pinned_struct, define_pod_struct, method_table};
use sound::prelude::*;
use sound::{ChannelIf, Hz, PcmChannel, PcmChannelCaps, PcmDir, PcmTrig, SndDbuf};
use virtio::Virtqueue;
use virtio::prelude::*;

const VTSND_TX_INFLIGHT: u32 = 2;

define_pod_struct! {
    #[derive(Debug, Default)]
    pub struct VtSoundTxMsg {
        hdr: VtSoundPcmXfer,
        status: VtSoundPcmStatus,
        epoch: u32,
    }
}

define_pinned_struct! {
    // The PCM channel data
    #[derive(Default)]
    pub struct VtSoundChannel {
        // virtio sound device stream ID
        stream_id: u32,
        dir: PcmDir,

        caps: PcmChannelCaps,
        channels_min: u8,
        channels_max: u8,
        rates_bitmap: u64,

        chan: OnceInit<PcmChannel<VtSoundDriver>>,

        pub state: Mutex<VtSoundChannelState>,
        drained: Channel,
    }
}

impl VtSoundChannel {
    pub fn new(stream_id: usize, info: VtSoundPcmInfo) -> Self {
        let stream_id = stream_id.try_into().unwrap();
        let vtsnd_dir = VtSoundDirection::try_from(info.direction).unwrap();
        let dir = match vtsnd_dir {
            VtSoundDirection::Output => PCMDIR_PLAY,
            VtSoundDirection::Input => PCMDIR_REC,
        };
        let rates_bitmap = info.rates;
        let minrate = VtSoundPcmRate::try_from(rates_bitmap.trailing_zeros()).unwrap();
        let maxrate = VtSoundPcmRate::try_from(64 - rates_bitmap.leading_zeros() - 1).unwrap();

        let mut fmtlist = Vec::with_capacity(4, M_DEVBUF, M_WAITOK);
        let formats_bitmap = info.formats;

        for (f, vtf) in VtSoundPcmFormat::supported_formats() {
            let bit = 1 << vtf as u64;
            if formats_bitmap & bit != 0 {
                fmtlist.push_within_capacity(f).unwrap();
            }
        }
        fmtlist.push_within_capacity(0).unwrap();

        let caps = PcmChannelCaps::new(minrate.into_hz(), maxrate.into_hz(), fmtlist).unwrap();

        let mut res = Self {
            stream_id,

            dir,
            caps,
            channels_min: info.channels_min,
            channels_max: info.channels_max,
            rates_bitmap,

            ..Default::default()
        };
        res.state.get_mut().params_changed = true;
        res
    }

    pub fn get_dir(&self) -> PcmDir {
        self.dir
    }
}

#[derive(Debug, Default, Copy, Clone, PartialEq, Eq)]
enum VtSoundStream {
    #[default]
    Released,
    Prepared,
    Running,
    Draining,
}

#[derive(Default)]
pub struct VtSoundChannelState {
    sc: Option<Ptr<Softc<VtSoundSoftc>>>,
    dbuf: Option<Ptr<SndDbuf>>,
    rate: VtSoundPcmRate,
    fmt: VtSoundPcmFormat,
    params_changed: bool,
    stream: VtSoundStream,
    ptr: u32,
    inflight: u32,
    queued: u32,
    epoch: u32,
}

// Use the control virtqueue to set the PCM stream parameters for the channel. This uses polling so
// it will block until the device responds.
fn vtsnd_set_params(
    sc: &VtSoundSoftc,
    chan: &VtSoundChannel,
    dbuf: &SndDbuf,
    format: VtSoundPcmFormat,
    rate: VtSoundPcmRate,
) -> Result<()> {
    let stream_id = chan.stream_id;
    let hdr = VtSoundPcmHdr {
        hdr: VtSoundPcmReq::SetParams as u32,
        stream_id,
    };
    let req = VtSoundPcmSetParams {
            hdr,
            buffer_bytes: dbuf.buffer_size(),
            period_bytes: dbuf.block_size(),
            features: 0,
            channels: 2,
            format: format as u64 as u8,
            rate: rate as u64 as u8,
            _padding: 0,
    };
    let mut resp = 0xdeadbeefu32;
    let mut list = LocalSgList::<4>::new();
    list.append_readable(&req)?;
    list.append_writeable(&mut resp)?;

    let mut controlq = mtx_lock(sc.controlq.get());
    virtqueue_enqueue_and_wait(&mut controlq, &mut list)?;
    mtx_unlock(controlq);

    if resp != VtSoundStatus::NoErr as u32 {
        return Err(EINVAL);
    }
    Ok(())
}

// Use the control virtqueue to request a state change for the PCM stream. This uses polling so it
// will block until the device responds.
fn vtsnd_stream_req(sc: &VtSoundSoftc, chan: &VtSoundChannel, state_req: VtSoundPcmReq) -> Result<()> {
    let stream_id = chan.stream_id;
    assert!(state_req != VtSoundPcmReq::Info);
    assert!(state_req != VtSoundPcmReq::SetParams);

    let req = VtSoundPcmHdr {
            hdr: state_req as u32,
            stream_id,
    };
    let mut resp = 0xdeadbeefu32;
    let mut list = LocalSgList::<4>::new();
    list.append_readable(&req)?;
    list.append_writeable(&mut resp)?;

    let mut controlq = mtx_lock(sc.controlq.get());
    virtqueue_enqueue_and_wait(&mut controlq, &mut list)?;
    mtx_unlock(controlq);

    if resp != VtSoundStatus::NoErr as u32 {
        return Err(EINVAL);
    }
    Ok(())
}

fn vtsnd_stream_stop(
    sc: &VtSoundSoftc,
    chan: &VtSoundChannel,
    state: &mut VtSoundChannelState,
) -> Result<()> {
    if matches!(state.stream, VtSoundStream::Running | VtSoundStream::Draining) {
        state.stream = VtSoundStream::Prepared;
        vtsnd_stream_req(sc, chan, VtSoundPcmReq::Stop)?;
    }
    if state.stream == VtSoundStream::Prepared {
        state.stream = VtSoundStream::Released;
        vtsnd_stream_req(sc, chan, VtSoundPcmReq::Release)?;
    }
    Ok(())
}

fn vtsnd_tx_submit(
    txq: &mut Virtqueue<SgContext<VtSoundTxMsg, SndDbuf>>,
    state: &mut VtSoundChannelState,
    ctx: Box<SgContext<VtSoundTxMsg, SndDbuf>>,
) -> Result<()> {
    let dbuf = state.dbuf.as_ref().ok_or(ENXIO)?;
    let offset = (state.ptr + state.queued * dbuf.block_size()) % dbuf.buffer_size();
    let block = SndDbuf::block(sndbuf_ref(dbuf), offset)?;

    let sg = SgList::<_, _, 3>::new(ctx);
    sg.append_readable(&sg.data().hdr)?;
    sg.append_readable_dma(block)?;
    sg.append_writeable(&sg.data().status)?;
    virtqueue_enqueue(txq, sg)?;

    state.queued += 1;
    Ok(())
}

fn vtsnd_tx_complete(state: &mut VtSoundChannelState) {
    if let Some(dbuf) = state.dbuf.as_ref() {
        state.ptr = (state.ptr + dbuf.block_size()) % dbuf.buffer_size();
    }
}

pub extern "C" fn vtsnd_txq_intr(sc: &Softc<VtSoundSoftc>) {
    let chans = sc.chans.get();
    let txq_mtx = sc.txq.get();
    loop {
        let mut txq = mtx_lock(txq_mtx);
        let Some((ctx, _len)) = virtqueue_dequeue(&mut txq) else {
            if virtqueue_enable_intr(&txq) == 0 {
                return;
            }
            virtqueue_disable_intr(&txq);
            continue;
        };
        mtx_unlock(txq);

        let stream_id = ctx.data().hdr.stream_id;
        let Some(chan) = chans.iter().find(|c| c.stream_id == stream_id) else {
            continue;
        };

        let mut state = mtx_lock(&chan.state);
        let same_epoch = ctx.data().epoch == state.epoch;
        if same_epoch {
            state.queued -= 1;
        }
        let current = same_epoch && state.stream == VtSoundStream::Running;
        if current {
            vtsnd_tx_complete(&mut state);
        }
        mtx_unlock(state);

        if current {
            chn_intr(chan.chan.get());
        }

        let mut state = mtx_lock(&chan.state);
        let mut txq = mtx_lock(txq_mtx);
        let resubmitted = current
            && ctx.data().epoch == state.epoch
            && state.stream == VtSoundStream::Running
            && vtsnd_tx_submit(&mut txq, &mut state, ctx).is_ok();
        if resubmitted {
            virtqueue_notify(&mut txq);
        } else {
            state.inflight -= 1;
            wakeup(&chan.drained);
        }
        mtx_unlock(txq);

        if state.stream == VtSoundStream::Draining && state.queued == 0 {
            let _ = vtsnd_stream_stop(sc, chan, &mut state);
        }
    }
}

fn vtsnd_tx_start(
    sc: &VtSoundSoftc,
    chan: &VtSoundChannel,
    state: &mut VtSoundChannelState,
) -> Result<()> {
    state.epoch = state.epoch.wrapping_add(1);
    state.queued = 0;
    state.ptr = 0;
    let mut txq = mtx_lock(sc.txq.get());
    while state.queued < VTSND_TX_INFLIGHT {
        let msg = VtSoundTxMsg {
            hdr: VtSoundPcmXfer {
                stream_id: chan.stream_id,
            },
            status: VtSoundPcmStatus::default(),
            epoch: state.epoch,
        };
        let ctx = SgContext::new(msg, M_NOWAIT)?;
        vtsnd_tx_submit(&mut txq, state, ctx)?;
        state.inflight += 1;
    }
    virtqueue_notify(&mut txq);
    Ok(())
}

// Implement the rust side of the channel_if methods in the method table
impl ChannelIf for VtSoundChannelClass {
    // The type of the data owned by the channel interface after init
    type Channel = InnerArc<VtSoundChannel>;

    type Driver = VtSoundDriver;

    fn channel_init(
        sc: &Softc<VtSoundSoftc>,
        ch: &InnerArc<VtSoundChannel>,
        buf: &SndDbuf,
        c: PcmChannel<Self::Driver>,
        dir: PcmDir,
    ) {
        let kb = 1024;
        let min_sz = 2 * kb;
        let max_sz = 64 * kb;
        let default = 32 * kb;
        let buf_sz = pcm_getbuffersize(sc.device(), min_sz..max_sz, default);

        mtx_init(ch.pin_field().state, c"vtsnd", None, None);
        ch.chan.init(c);

        let flags = Some(BUS_DMA_ZERO);
        match sndbuf_alloc(buf, &sc.dma_tag, flags, buf_sz as u32) {
            Ok(()) => {
                let mut state = mtx_lock(&ch.state);
                state.dbuf = Some(sndbuf_ref(buf));
                state.sc = Some(sc.acquire_ptr());
            },
            Err(e) => device_println!(sc.device(), "sndbuf_alloc failed {e:?}"),
        }
    }

    fn channel_free(_: kobj_t, chan: Arc<VtSoundChannel>) -> Result<()> {
        let mut state = mtx_lock(&chan.state);
        let sc = state.sc.take().unwrap();
        let _ = vtsnd_stream_stop(&sc, &chan, &mut state);
        while state.inflight != 0 {
            (state, _) = mtx_sleep(&chan.drained, state, PWAIT, c"vtsndfr", hz());
        }
        state.dbuf = None;
        Ok(())
    }

    fn channel_trigger(_: kobj_t, chan: &InnerArc<VtSoundChannel>, go: PcmTrig) -> Result<()> {
        let mut state = mtx_lock(&chan.state);
        let sc = state.sc.as_ref().unwrap().acquire_ptr();
        match go {
            PCMTRIG_START => {
                vtsnd_stream_stop(&sc, &chan, &mut state)?;
                if state.params_changed {
                    let dbuf = state.dbuf.as_ref().ok_or(ENXIO)?;
                    vtsnd_set_params(&sc, &chan, dbuf, state.fmt, state.rate)?;
                    state.params_changed = false;
                }
                vtsnd_stream_req(&sc, &chan, VtSoundPcmReq::Prepare)?;
                state.stream = VtSoundStream::Prepared;
                vtsnd_tx_start(&sc, &chan, &mut state)?;
                vtsnd_stream_req(&sc, &chan, VtSoundPcmReq::Start)?;
                state.stream = VtSoundStream::Running;
            }
            PCMTRIG_STOP | PCMTRIG_ABORT => {
                if state.queued == 0 {
                    vtsnd_stream_stop(&sc, &chan, &mut state)?;
                } else if state.stream == VtSoundStream::Running {
                    state.stream = VtSoundStream::Draining;
                }
            }
            PCMTRIG_EMLDMAWR | PCMTRIG_EMLDMARD => {}
            _ => device_println!(sc.device(), "ignoring invalid channel_trigger"),
        }
        Ok(())
    }

    fn channel_setformat(_: kobj_t, chan: &InnerArc<VtSoundChannel>, format: u32) -> Result<()> {
        for fmt in chan.caps.get_fmtlist() {
            if format == *fmt {
                let vtsnd_fmt = VtSoundPcmFormat::new(format).unwrap();

                let mut state = mtx_lock(&chan.state);
                if state.fmt != vtsnd_fmt {
                    state.fmt = vtsnd_fmt;
                    state.params_changed = true;
                }
                return Ok(());
            }
        }
        Err(EINVAL)
    }

    fn channel_setspeed(_: kobj_t, chan: &InnerArc<VtSoundChannel>, speed: Hz) -> Hz {
        let minspeed = chan.caps.get_minspeed();
        let maxspeed = chan.caps.get_maxspeed();
        let limited_speed = if speed < minspeed {
            minspeed
        } else if speed > maxspeed {
            maxspeed
        } else {
            speed
        };
        // Just pick the closest rate
        let closest_rate = VtSoundPcmRate::closest_to(limited_speed, chan.rates_bitmap);

        let mut state = mtx_lock(&chan.state);
        if state.rate != closest_rate {
            state.rate = closest_rate;
            state.params_changed = true;
        }

        closest_rate.into_hz()
    }

    fn channel_setblocksize(_: kobj_t, chan: &InnerArc<VtSoundChannel>, req_block_size: u32) -> u32 {
        let mut state = mtx_lock(&chan.state);
        let Some(dbuf) = state.dbuf.as_ref() else {
            return 0;
        };
        // The period/block size must be at most half the entire buffer size
        let max_block_size = dbuf.buffer_size() / 2;
        if dbuf.block_size() == max_block_size {
            return max_block_size;
        }
        if sndbuf_resize(dbuf, 2, max_block_size).is_err() {
            return dbuf.block_size();
        }
        state.params_changed = true;
        max_block_size
    }

    fn channel_getptr(_: kobj_t, chan: &InnerArc<VtSoundChannel>) -> u32 {
        mtx_lock(&chan.state).ptr
    }

    fn channel_getcaps(_: kobj_t, chan: &InnerArc<VtSoundChannel>) -> *mut pcmchan_caps {
        chan.caps.as_ptr()
    }
}

// Define the kobj class for the PCM channel
define_class! {
    static vtsnd_chan: VtSoundChannelClass = {
        name: c"vtsnd_chan",
        methods: vtsnd_chan_methods,
    }
}

// Define the size and layout of the kobj class
impl KobjLayout for VtSoundChannelClass {
    // Use the same type specified in the CHANNEL_DECLARE macro in C. Using the incorrect type here
    // would trigger a compiler error in impl ChannelIf for VtSoundChannelClass
    type Layout = kobj;
}

// Define the method table for the PCM channel kobj class
method_table! {
    vtsnd_chan, VtSoundChannelClass,
    static vtsnd_chan_methods = {
        channel_init: vtsnd_chan_init,
        channel_free: vtsnd_chan_free,
        channel_setformat: vtsnd_chan_setformat,
        channel_setspeed: vtsnd_chan_setspeed,
        channel_setblocksize: vtsnd_chan_setblocksize,
        channel_getptr: vtsnd_chan_getptr,
        channel_getcaps: vtsnd_chan_getcaps,
        channel_trigger: vtsnd_chan_trigger,
    };
    // When using kobj interfaces defined outside the kpi crate, the crates need to be listed
    // explicitly.
    with interfaces from { sound };
}
