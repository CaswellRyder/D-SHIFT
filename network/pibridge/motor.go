package pibridge

import (
	"context"
	"crypto/rand"
	"encoding/binary"
	"errors"
	"fmt"
	"io"
	"math"
	"sync"
	"sync/atomic"
	"time"

	"dtr.local/link/protocol"
)

const (
	motorPeriod            = 50 * time.Millisecond
	motorProbePeriod       = time.Second
	motorStatusLease       = 300 * time.Millisecond
	motorE2Keepalive       = 180 * time.Millisecond
	motorAxisMinGap        = 15 * time.Millisecond
	motorDefaultReadSettle = 1500 * time.Microsecond
	maxTransientE1Failures = 3
	motorDiagPeriod        = 500 * time.Millisecond
	motorDiagRetry         = 5 * time.Second
)

type motorIntent struct {
	epoch                               uint64
	mode                                uint8
	hold, armHold, guidance             bool
	axes                                [4]float64
	fan                                 string
	manualDeadline, controlDeadline     time.Time
	estopEpoch, resetEpoch, disarmEpoch uint64
}

type MotorLink struct {
	device                        io.ReadWriteCloser
	source                        *Source
	session                       uint32
	e1Seq, e2Seq                  uint16
	nextProbe                     time.Time
	synced                        bool
	e1Failures                    int
	estopAck, resetAck, disarmAck uint64
	estopAttempt, disarmAttempt   uint64
	staleDisarmEpoch              uint64
	lastE2Seq                     uint64
	lastE2At                      time.Time
	lastE2Epoch                   uint32
	lastE2Mode                    uint8
	hasLastE2                     bool
	lastCycleAt                   time.Time
	readSettle                    time.Duration
	lastDiagAttempt               time.Time

	mu                sync.Mutex
	intent            motorIntent
	faultHold         bool
	espEstopped       bool
	status            *protocol.ESPStatus
	lastE3            E3
	hasE3             bool
	statusAt          time.Time
	busErrors         uint64
	lastError         string
	diag              protocol.ESPDiag
	diagAt            time.Time
	diagErrors        uint64
	diagFailures      int
	syncBarrierEpoch  atomic.Uint64
	pauseBarrierEpoch atomic.Uint64

	wake       chan struct{}
	urgentWake chan struct{}
	closed     chan struct{}
	closeOnce  sync.Once
	closeError error
}

func newMotorLink(device io.ReadWriteCloser) (*MotorLink, error) {
	var nonce [4]byte
	for {
		if _, err := rand.Read(nonce[:]); err != nil {
			return nil, err
		}
		if session := binary.LittleEndian.Uint32(nonce[:]); session != 0 {
			return &MotorLink{
				device: device, session: session, intent: motorIntent{mode: ESPPause, epoch: 1},
				wake:       make(chan struct{}, 1),
				urgentWake: make(chan struct{}, 1),
				closed:     make(chan struct{}),
			}, nil
		}
	}
}

func (l *MotorLink) Close() error {
	l.closeOnce.Do(func() { close(l.closed); l.closeError = l.device.Close() })
	return l.closeError
}

// Update publishes the latest intent without waiting for the bus.
func (l *MotorLink) Update(intent motorIntent) {
	l.mu.Lock()
	old := l.intent
	l.intent = intent
	if !intent.hold {
		l.faultHold = false
	}
	l.mu.Unlock()
	if intent.mode != old.mode || intent.epoch != old.epoch || (old.hold && !intent.hold) ||
		intent.fan != old.fan || intent.estopEpoch != old.estopEpoch || intent.disarmEpoch != old.disarmEpoch {
		select {
		case l.urgentWake <- struct{}{}:
		default:
		}
		return
	}
	if (!old.hold && intent.hold) || intent.axes != old.axes {
		select {
		case l.wake <- struct{}{}:
		default:
		}
	}
}

// Run is the sole owner of bus transactions.
func (l *MotorLink) Run(ctx context.Context) {
	ticker := time.NewTicker(motorPeriod)
	defer ticker.Stop()
	for {
		select {
		case <-ctx.Done():
			return
		case <-l.closed:
			return
		default:
		}
		now := time.Now()
		l.lastCycleAt = now
		l.cycle(now)
		select {
		case <-ctx.Done():
			return
		case <-l.closed:
			return
		case <-ticker.C:
		case <-l.urgentWake:
		case <-l.wake:
			if wait := motorAxisMinGap - time.Since(l.lastCycleAt); wait > 0 {
				timer := time.NewTimer(wait)
				select {
				case <-ctx.Done():
					timer.Stop()
					return
				case <-l.closed:
					timer.Stop()
					return
				case <-l.urgentWake:
					timer.Stop()
				case <-timer.C:
				}
			}
		}
	}
}

func remainingTTL(deadline, now time.Time) uint8 {
	steps := deadline.Sub(now.Add(20*time.Millisecond)) / (10 * time.Millisecond)
	return uint8(max(0, min(30, steps)))
}

func (l *MotorLink) cycle(now time.Time) {
	l.mu.Lock()
	intent, faultHold := l.intent, l.faultHold
	l.mu.Unlock()
	estop := intent.estopEpoch > l.estopAck
	reset := intent.resetEpoch > l.resetAck && intent.mode != ESPEstop
	disarm := intent.disarmEpoch > l.disarmAck
	urgent := (estop && intent.estopEpoch != l.estopAttempt) || (disarm && intent.disarmEpoch != l.disarmAttempt)
	if now.Before(l.nextProbe) && !urgent {
		return
	}
	l.e1Seq++
	e := E1{Session: l.session, Seq: l.e1Seq, ControlEpoch: uint32(intent.epoch), Mode: intent.mode}
	syncing := !l.synced
	switch {
	case syncing:
		e.Mode, e.Flags = ESPPause, E1SessionSync
		if estop {
			e.ControlEpoch = uint32(intent.estopEpoch)
		} else if reset {
			e.ControlEpoch = uint32(intent.resetEpoch - 1)
		} else if disarm {
			// Sync can latch PAUSE. Keep the disarm epoch even if the
			// controller is already newer and rejects this frame as stale.
			e.ControlEpoch = uint32(intent.disarmEpoch)
		}
		if estop || intent.mode == ESPEstop {
			e.Mode = ESPEstop
		}
		if disarm {
			e.Flags |= E1DisarmRequest
		}
	case estop || intent.mode == ESPEstop:
		e.Mode = ESPEstop
		if estop {
			e.ControlEpoch = uint32(intent.estopEpoch)
		}
		if disarm {
			e.Flags |= E1DisarmRequest
		}
	case reset:
		e.Mode, e.Flags = ESPPause, E1ResetEstop
		e.ControlEpoch = uint32(intent.resetEpoch)
		if disarm {
			e.Flags |= E1DisarmRequest
		}
	case disarm:
		e.Mode, e.Flags = ESPPause, E1DisarmRequest
		if l.staleDisarmEpoch != intent.disarmEpoch {
			e.ControlEpoch = uint32(intent.disarmEpoch)
		}
		if intent.epoch > intent.disarmEpoch && intent.mode > ESPPause && now.Before(intent.controlDeadline) {
			// A newer Resume must get its own epoch. Send neutral MANUAL
			// with DISARM_REQ so this frame cannot latch PAUSE at that epoch.
			e.Mode = ESPManual
		}
	case !now.Before(intent.controlDeadline):
		e.Mode = ESPPause
	case e.Mode == ESPManual && intent.hold && !faultHold:
		if ttl := remainingTTL(intent.manualDeadline, now); ttl != 0 {
			e.TTL10MS = ttl
			e.Flags = E1Deadman | E1ManualAxesValid
			if intent.armHold {
				e.Flags |= E1ArmHold
			} else if intent.fan == "suction" {
				e.Flags |= E1FanSuction
			} else if intent.fan == "blow" {
				e.Flags |= E1FanBlow
			}
			for i, axis := range intent.axes {
				e.Axes[i] = int16(math.Round(axis * 1000))
			}
		}
	}
	if e.Mode == ESPEstop {
		l.estopAttempt = intent.estopEpoch
	}
	if e.Flags&E1DisarmRequest != 0 {
		l.disarmAttempt = intent.disarmEpoch
	}
	frame, err := EncodeE1(e)
	if err == nil {
		err = l.write(frame)
	}
	if err != nil {
		l.failedE1("E1 write", now)
		return
	}
	e1, err := l.read(MagicE1, e.Seq)
	if err != nil {
		l.failedE1("E3 read after E1", now)
		return
	}
	l.e1Failures = 0
	l.synced = !(e1.AckResult == AckRejected && e1.RejectReason == rejectSession)
	if !l.synced {
		l.hasLastE2 = false
	}
	l.nextProbe = time.Time{}
	if !l.synced {
		l.nextProbe = now.Add(motorProbePeriod)
	}
	if e.Mode == ESPEstop && e1.AckResult != AckRejected && e1.Flags&E3EstopLatched != 0 {
		l.estopAck = intent.estopEpoch
	}
	if e.Flags&E1ResetEstop != 0 && e1.AckResult != AckRejected && e1.Flags&E3EstopLatched == 0 {
		l.resetAck = intent.resetEpoch
	}
	if e.Flags&E1DisarmRequest != 0 {
		// Firmware disarms after accepting the sequence, before checking
		// whether the requested mode may exit PAUSE or E-stop.
		if e1.LastE1Seq == e.Seq && e1.Flags&E3Armed == 0 {
			l.disarmAck = intent.disarmEpoch
		} else if e1.AckResult == AckRejected && e1.RejectReason == rejectEpoch && e.ControlEpoch == uint32(intent.disarmEpoch) {
			l.staleDisarmEpoch = intent.disarmEpoch
		}
	}
	l.mu.Lock()
	l.espEstopped = e1.Flags&E3EstopLatched != 0
	l.mu.Unlock()
	st := e1
	diagEligible := l.synced && !estop && !disarm
	if l.synced && e.Mode >= ESPManual && e.Flags&E1DisarmRequest == 0 &&
		(e1.Mode == ESPManual || e1.Mode == ESPAuto) && intent.guidance && l.source != nil {
		l.mu.Lock()
		current := l.intent.epoch == intent.epoch && l.intent.mode == intent.mode
		l.mu.Unlock()
		fetched := time.Now()
		if current && fetched.Before(intent.controlDeadline) {
			g := l.source.Guidance(fetched)
			if guidance, ok := g.motorFrame(fetched, l.session, l.e2Seq+1, e.ControlEpoch); ok {
				needE2 := !l.hasLastE2 || g.Seq != l.lastE2Seq || e.ControlEpoch != l.lastE2Epoch ||
					e.Mode != l.lastE2Mode || fetched.Sub(l.lastE2At) >= motorE2Keepalive
				if needE2 {
					l.e2Seq++
					frame, err := EncodeE2(guidance)
					if err == nil {
						err = l.write(frame)
					}
					operation := "E2 write"
					if err == nil {
						operation = "E3 read after E2"
						var e2 E3
						e2, err = l.read(MagicE2, l.e2Seq)
						if err == nil {
							st = e2
							l.lastE2Seq = g.Seq
							l.lastE2At = fetched
							l.lastE2Epoch = e.ControlEpoch
							l.lastE2Mode = e.Mode
							l.hasLastE2 = true
						}
					}
					if err != nil {
						diagEligible = false
						l.hasLastE2 = false
						manual := e.Mode == ESPManual || e1.Mode == ESPManual
						l.recordFailure(operation, now, !manual)
						if !manual {
							return
						}
					}
				}
			}
		}
	}
	l.mu.Lock()
	if e1.AckResult == AckRejected && e.Flags&E1ManualAxesValid != 0 && !intent.armHold &&
		l.intent.hold && l.intent.epoch == intent.epoch {
		l.faultHold = true
	}
	if syncing && l.synced && e1.AckResult != AckRejected && intent.mode > ESPPause && e1.Mode == ESPPause && e.ControlEpoch == uint32(intent.epoch) {
		// A PAUSE sync latches the controller at this epoch. A fresh operator
		// Resume must advance it before the link can drive the controller.
		l.syncBarrierEpoch.Store(intent.epoch)
	}
	if !syncing && l.synced && e1.AckResult == AckRejected && e1.RejectReason == rejectControllerGate &&
		(e1.Mode == ESPPause || e1.Mode == ESPFailsafe) && e.Mode > ESPPause && e.Flags&E1DisarmRequest == 0 &&
		e.ControlEpoch == uint32(intent.epoch) {
		// The controller latched PAUSE on its own (E1 silence failsafe) at the
		// current epoch and gates every MANUAL/AUTO frame until a newer one.
		// Only a fresh operator Resume can clear it, so pause the link too.
		l.pauseBarrierEpoch.Store(intent.epoch)
	}
	l.espEstopped = st.Flags&E3EstopLatched != 0
	l.status = nil
	l.lastE3 = st
	l.hasE3 = true
	l.statusAt = time.Now()
	diagEligible = diagEligible && l.intent.estopEpoch == intent.estopEpoch &&
		l.intent.disarmEpoch == intent.disarmEpoch
	l.mu.Unlock()
	if diagEligible {
		l.pollDiag(now)
	}
}

func (l *MotorLink) syncBarrier() uint64 {
	return l.syncBarrierEpoch.Load()
}

func (l *MotorLink) pauseBarrier() uint64 {
	return l.pauseBarrierEpoch.Load()
}

func (l *MotorLink) write(p [FrameSize]byte) error {
	n, err := l.device.Write(p[:])
	if err == nil && n != len(p) {
		err = io.ErrShortWrite
	}
	return err
}

func (l *MotorLink) read(magic uint8, seq uint16) (E3, error) {
	if l.readSettle > 0 {
		time.Sleep(l.readSettle)
	}
	const attempts = 4
	for attempt := 0; attempt < attempts; attempt++ {
		var wire [FrameSize]byte
		n, err := l.device.Read(wire[:])
		if err == nil && n == len(wire) {
			st, err := DecodeE3(wire[:])
			if err == nil && st.Session == l.session && st.AckMagic == magic && st.AckSeq == seq {
				return st, nil
			}
		}
		if attempt+1 < attempts {
			time.Sleep(2 * time.Millisecond)
		}
	}
	return E3{}, errors.New("no matching E3 acknowledgement")
}

func (l *MotorLink) pollDiag(now time.Time) {
	// Only the bus worker updates the attempt schedule and failure streak.
	period := motorDiagPeriod
	if l.diagFailures >= 3 {
		period = motorDiagRetry
	}
	if now.Sub(l.lastDiagAttempt) < period {
		return
	}
	l.lastDiagAttempt = now
	if l.write(EncodeE4()) == nil {
		if l.readSettle > 0 {
			time.Sleep(l.readSettle)
		}
		for range 2 {
			var wire [FrameSize]byte
			if n, err := l.device.Read(wire[:]); err == nil && n == len(wire) {
				if diag, err := DecodeE5(wire[:]); err == nil {
					l.mu.Lock()
					l.diag, l.diagAt = diag, time.Now()
					l.diagFailures = 0
					l.mu.Unlock()
					return
				}
			}
		}
	}
	l.mu.Lock()
	l.diagErrors++
	l.diagFailures = min(3, l.diagFailures+1)
	l.mu.Unlock()
}

func (l *MotorLink) failedE1(operation string, now time.Time) {
	l.e1Failures++
	l.recordFailure(operation, now, !l.synced || l.e1Failures > maxTransientE1Failures)
}

func (l *MotorLink) recordFailure(operation string, now time.Time, disconnect bool) {
	l.mu.Lock()
	defer l.mu.Unlock()
	l.busErrors++
	l.lastError = operation
	if disconnect {
		l.synced = false
		l.hasLastE2 = false
		l.nextProbe = now.Add(motorProbePeriod)
		l.status = nil
		l.hasE3 = false
		l.faultHold = l.intent.hold
	}
}

func (l *MotorLink) ESPEstopped() bool {
	l.mu.Lock()
	defer l.mu.Unlock()
	return l.espEstopped
}

func knownAge(ms uint16) *uint16 {
	if ms == UnknownAge {
		return nil
	}
	return &ms
}

func (l *MotorLink) decodeStatus(st E3) *protocol.ESPStatus {
	modes := [...]string{"estop", "pause", "manual", "auto", "failsafe"}
	owners := [...]string{"none", "local_pilot", "remote_manual", "vision"}
	results := [...]string{"NONE", "RECEIVED", "APPLIED", "SHADOW_LOGGED", "REJECTED"}
	reasons := [...]string{"NONE", "BAD_FRAME", "BAD_OP", "DEADMAN", "PILOT_OVERRIDE", "STALE", "SESSION", "CONTROLLER_GATE", "EPOCH", "SOURCE"}
	s := &protocol.ESPStatus{
		Connected: true, Mode: modes[st.Mode], Owner: owners[st.Owner],
		Armed: st.Flags&E3Armed != 0, Failsafe: st.Flags&E3Failsafe != 0, EstopLatched: st.Flags&E3EstopLatched != 0,
		ManualFresh: st.Flags&E3ManualFresh != 0, VisionFresh: st.Flags&E3VisionFresh != 0, FanActive: st.Flags&E3FanActive != 0,
		PhysicalEnable: st.Flags&E3PhysicalEnable != 0, NeedsSwitchCycle: st.Flags&E3NeedsSwitchCycle != 0,
		E1AgeMS: knownAge(st.E1AgeMS), E2AgeMS: knownAge(st.E2AgeMS), LastE1Seq: st.LastE1Seq, LastE2Seq: st.LastE2Seq,
		AckMagic: "NONE", AckSeq: st.AckSeq, AckResult: results[st.AckResult], RejectReason: reasons[st.RejectReason],
	}
	switch st.AckMagic {
	case MagicE1:
		s.AckMagic = "E1"
	case MagicE2:
		s.AckMagic = "E2"
	}
	if st.BatteryDV != 0xFF {
		v := float64(st.BatteryDV) / 10
		s.BatteryV = &v
	}
	return s
}

func (l *MotorLink) snapshot(now time.Time) (*protocol.ESPStatus, string) {
	l.mu.Lock()
	age := now.Sub(l.statusAt)
	if (l.status == nil && !l.hasE3) || age >= motorStatusLease {
		status := fmt.Sprintf("disconnected; last_error=%s; bus_errors=%d", l.lastError, l.busErrors)
		l.mu.Unlock()
		return nil, status
	}
	override, raw, busErrors, lastError, faultHold := l.status, l.lastE3, l.busErrors, l.lastError, l.faultHold
	var diag *protocol.ESPDiag
	switch {
	case l.diagFailures >= 3:
		diag = &protocol.ESPDiag{Errors: l.diagErrors}
	case !l.diagAt.IsZero():
		d := l.diag
		d.AgeMS = uint64(max(0, now.Sub(l.diagAt).Milliseconds()))
		d.Errors = l.diagErrors
		diag = &d
	}
	l.mu.Unlock()
	var s *protocol.ESPStatus
	if override != nil {
		copyVal := *override
		s = &copyVal
	} else {
		s = l.decodeStatus(raw)
	}
	s.AgeMS = uint64(max(0, age.Milliseconds()))
	s.BusErrors, s.LastError = busErrors, lastError
	if diag != nil {
		s.Diag = diag
	}
	status := fmt.Sprintf("esp %s, %s, %s", s.Mode, s.Owner, s.AckResult)
	if faultHold {
		status += ", input_reset_required=true"
	}
	return s, status
}

func (l *MotorLink) Status() string {
	_, status := l.snapshot(time.Now())
	return status
}
