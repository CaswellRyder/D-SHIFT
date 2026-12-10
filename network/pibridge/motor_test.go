package pibridge

import (
	"context"
	"encoding/binary"
	"encoding/hex"
	"io"
	"net"
	"strings"
	"sync"
	"sync/atomic"
	"testing"
	"time"

	"dtr.local/link/protocol"
)

const (
	goldenE1 = "e1020403020134124433221102031be80306ff000018fcde"
	goldenE2 = "e20204030201cdab560301005b44d20483ffffff360105b5"
	goldenE3 = "e30204030201cdabe202000303710d0014003412cdab7eeb"
	goldenE5 = "e502010e110485ffff7f0080bc020cfee80318fcc7cdab41"
)

func TestMotorDiagnosticsWire(t *testing.T) {
	e4 := EncodeE4()
	if hex.EncodeToString(e4[:]) != "e40200000000000000000000000000000000000000000092" {
		t.Fatalf("wrong E4: %x", e4)
	}
	wire, _ := hex.DecodeString(goldenE5)
	d, err := DecodeE5(wire)
	if err != nil || !d.OK || d.Rev != 1 || d.Build != "flight" || d.Airframe != "4fan" || d.ESC != "3d" ||
		!d.Ready || d.HWFault || d.IMU != "disabled" || d.IMUFresh || d.GPR != nil || !d.Arming ||
		d.Release || d.Stopping || d.ArmMS != 1990 || d.UptimeS != 0xabcd ||
		d.Motors != [4]int16{700, -500, 1000, -1000} {
		t.Fatalf("E5 fixture: %+v, %v", d, err)
	}
	wire[23] ^= 1
	if _, err := DecodeE5(wire); err == nil {
		t.Fatal("accepted bad E5 CRC")
	}
	if _, err := DecodeE5(wire[:23]); err == nil {
		t.Fatal("accepted short E5")
	}
}

func TestMotorDiagnosticsRetryAndUrgentControl(t *testing.T) {
	d := newMotorDevice(false)
	l, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	base := time.Now()
	cycle := func(elapsed time.Duration) *protocol.ESPStatus {
		t.Helper()
		l.cycle(base.Add(elapsed))
		st, status := l.snapshot(time.Now())
		if st == nil || st.BusErrors != 0 || !l.synced || l.e1Failures != 0 || !l.nextProbe.IsZero() ||
			st.AckSeq != l.e1Seq || !strings.HasPrefix(status, "esp ") {
			t.Fatalf("diagnostics disturbed E1 status: %+v %s", st, status)
		}
		return st
	}
	if st := cycle(0); st.Diag != nil || d.diagWrites != 1 || d.diagReads != 2 {
		t.Fatalf("initial failed attempt: %+v, writes=%d reads=%d", st.Diag, d.diagWrites, d.diagReads)
	}
	cycle(499 * time.Millisecond)
	if d.diagWrites != 1 {
		t.Fatal("polled before 500 ms")
	}
	l.Update(motorIntent{mode: ESPPause, epoch: 2, disarmEpoch: 2})
	cycle(500 * time.Millisecond)
	if d.diagWrites != 1 || l.disarmAck != 2 {
		t.Fatal("diagnostics ran during urgent disarm or disarm was not acknowledged")
	}
	cycle(550 * time.Millisecond)
	if st := cycle(1050 * time.Millisecond); st.Diag == nil || *st.Diag != (protocol.ESPDiag{Errors: 3}) {
		t.Fatalf("expected unsupported diagnostics: %+v", st.Diag)
	}
	d.diagReply, _ = hex.DecodeString(goldenE5)
	cycle(6049 * time.Millisecond)
	if d.diagWrites != 3 {
		t.Fatal("unsupported diagnostics polled before 5 s")
	}
	if st := cycle(6050 * time.Millisecond); st.Diag == nil || !st.Diag.OK || st.Diag.Errors != 3 ||
		d.diagWrites != 4 || d.diagReads != 7 {
		t.Fatalf("diagnostics did not recover: %+v, writes=%d reads=%d", st.Diag, d.diagWrites, d.diagReads)
	}
}

func TestMotorV2GoldenVectors(t *testing.T) {
	if crc8b([]byte("123456789")) != 0xF4 {
		t.Fatal("CRC vector")
	}
	e1, err := EncodeE1(E1{Session: 0x01020304, Seq: 0x1234, ControlEpoch: 0x11223344, Mode: ESPManual,
		Flags: E1Deadman | E1ManualAxesValid, TTL10MS: 27, Axes: [4]int16{1000, -250, 0, -1000}})
	if err != nil || hex.EncodeToString(e1[:]) != goldenE1 {
		t.Fatalf("E1 = %x, %v", e1, err)
	}
	e2, err := EncodeE2(E2{Session: 0x01020304, Seq: 0xabcd, Source: 'V', Cmd: 3, Phase: 1, Label: 0,
		Flags:           E2YawValid | E2ElevValid | E2FanRequested | E2FollowFresh | E2SearchRight,
		ControlEpochLow: 0x44, YawCD: 1234, ElevCM: -125, TravelCM: UnknownAge, AgeMS: 310, Lost100MS: 5})
	if err != nil || hex.EncodeToString(e2[:]) != goldenE2 {
		t.Fatalf("E2 = %x, %v", e2, err)
	}
	e3, _ := hex.DecodeString(goldenE3)
	expected := E3{Session: 0x01020304, AckSeq: 0xabcd, AckMagic: MagicE2, AckResult: AckApplied, Mode: ESPAuto,
		Owner: 3, Flags: E3Armed | E3VisionFresh | E3FanActive | E3PhysicalEnable, E1AgeMS: 13, E2AgeMS: 20,
		LastE1Seq: 0x1234, LastE2Seq: 0xabcd, BatteryDV: 126}
	if status, err := DecodeE3(e3); err != nil || status != expected {
		t.Fatalf("E3 = %+v, %v", status, err)
	}
	t.Logf("E1 %s\nE2 %s\nE3 %s", goldenE1, goldenE2, goldenE3)
}

func TestMotorV2Validation(t *testing.T) {
	for _, bad := range []E1{
		{Mode: ESPPause},
		{Session: 1, Mode: ESPFailsafe},
		{Session: 1, Mode: ESPManual, Flags: 0x80},
		{Session: 1, Mode: ESPManual, Flags: E1FanSuction},
		{Session: 1, Mode: ESPManual, Flags: E1Deadman | E1FanSuction | E1FanBlow},
		{Session: 1, Mode: ESPPause, Flags: E1Deadman | E1FanSuction},
		{Session: 1, Mode: ESPManual, Flags: E1Deadman | E1ArmHold | E1FanSuction},
		{Session: 1, Mode: ESPManual, Flags: E1Deadman | E1DisarmRequest | E1FanBlow},
		{Session: 1, Mode: ESPManual, Flags: E1ResetEstop},
		{Session: 1, Mode: ESPAuto, Flags: E1SessionSync},
		{Session: 1, Mode: ESPManual, Flags: E1ArmHold},
		{Session: 1, Mode: ESPManual, Flags: E1ManualAxesValid},
		{Session: 1, Mode: ESPManual, Flags: E1ManualAxesValid, TTL10MS: 31},
		{Session: 1, Mode: ESPManual, Flags: E1ManualAxesValid, TTL10MS: 1, Axes: [4]int16{1001}},
		{Session: 1, Mode: ESPManual, TTL10MS: 1},
		{Session: 1, Mode: ESPManual, Axes: [4]int16{1}},
	} {
		if _, err := EncodeE1(bad); err == nil {
			t.Errorf("accepted invalid E1 %+v", bad)
		}
	}
	for _, flag := range []uint8{E1FanSuction, E1FanBlow} {
		frame, err := EncodeE1(E1{Session: 1, Mode: ESPManual, Flags: E1Deadman | E1ManualAxesValid | flag, TTL10MS: 10})
		if err != nil || frame[13]&E1FanMask != flag {
			t.Errorf("rejected valid manual fan E1 flag %#x: frame=%x err=%v", flag, frame, err)
		}
	}
	for _, flags := range []uint8{E2EndOfScript, E2YawValid, E2ElevValid, E2TravelValid, E2SearchLeft | E2SearchRight} {
		if _, err := EncodeE2(E2{Session: 1, Source: 'V', Label: 0xff, Flags: flags, YawCD: UnknownSigned,
			ElevCM: UnknownSigned, TravelCM: UnknownAge}); err == nil {
			t.Errorf("accepted invalid E2 flags %#x", flags)
		}
	}
	for _, change := range [][2]byte{{0, MagicE2}, {1, 1}, {8, 0}, {9, 5}, {10, 9}, {11, 5}, {12, 4}} {
		raw, _ := hex.DecodeString(goldenE3)
		raw[change[0]] = change[1]
		raw[23] = crc8b(raw[:23])
		if _, err := DecodeE3(raw); err == nil {
			t.Errorf("accepted invalid E3 byte %d = %#x", change[0], change[1])
		}
	}
	raw, _ := hex.DecodeString(goldenE3)
	raw[23] ^= 1
	if _, err := DecodeE3(raw); err == nil {
		t.Fatal("accepted invalid E3 CRC")
	}
}

func TestMotorLeaseRounding(t *testing.T) {
	now := time.Now()
	for delta, want := range map[time.Duration]uint8{
		-1: 0, 0: 0, 20 * time.Millisecond: 0, 30*time.Millisecond - 1: 0, 30 * time.Millisecond: 1,
		299 * time.Millisecond: 27, 300 * time.Millisecond: 28, 319 * time.Millisecond: 29, time.Second: 30,
	} {
		if got := remainingTTL(now.Add(delta), now); got != want {
			t.Errorf("deadline delta %v: got %d, want %d", delta, got, want)
		}
	}
}

type motorDevice struct {
	last           [FrameSize]byte
	lastE1, lastE2 uint16
	mode, flags    uint8
	armedAt        time.Time
	nextArm        time.Time
	writes         chan [FrameSize]byte
	closed         chan struct{}
	once           sync.Once
	block          bool
	reject         atomic.Bool
	offline        atomic.Bool

	// Test-controlled device clock and error injection are set only in manual cycles.
	now        time.Time
	badSession bool
	badSeq     bool
	readErrors int
	e2ReadErr  bool
	e2WriteErr bool
	checkEpoch bool
	epoch      uint32
	pauseEpoch uint32
	rejectE1   uint8
	diagWrites int
	diagReads  int
	wantDiag   bool
	diagReply  []byte
}

func newMotorDevice(block bool) *motorDevice {
	return &motorDevice{writes: make(chan [FrameSize]byte, 100), closed: make(chan struct{}), block: block}
}

func (d *motorDevice) Write(p []byte) (int, error) {
	d.wantDiag = p[0] == MagicE4
	if d.wantDiag {
		d.diagWrites++
		return len(p), nil
	}
	copy(d.last[:], p)
	select {
	case d.writes <- d.last:
	case <-d.closed:
		return 0, io.EOF
	}
	if d.offline.Load() {
		return 0, io.ErrClosedPipe
	}
	if p[0] == MagicE2 && d.e2WriteErr {
		return 0, io.ErrClosedPipe
	}
	if p[0] == MagicE1 {
		mode := p[12]
		d.rejectE1 = 0
		if d.checkEpoch {
			epoch := binary.LittleEndian.Uint32(p[8:12])
			if epoch < d.epoch {
				d.rejectE1 = rejectEpoch
				return len(p), nil
			}
			d.epoch = epoch
			if mode == ESPPause {
				d.pauseEpoch = epoch
			}
			if mode > ESPPause && d.mode == ESPPause && epoch <= d.pauseEpoch {
				d.rejectE1 = 7
				mode = ESPPause
			}
		}
		d.mode = mode
		d.lastE1 = binary.LittleEndian.Uint16(p[6:8])
		if d.mode == ESPEstop {
			d.flags |= E3EstopLatched
			d.flags &^= E3Armed
		}
		if p[13]&E1ResetEstop != 0 {
			d.flags &^= E3EstopLatched
		}
		if p[13]&E1DisarmRequest != 0 {
			d.flags &^= E3Armed
		}
		if p[13]&E1ArmHold != 0 {
			if d.nextArm.IsZero() || d.now.After(d.nextArm) {
				d.armedAt = d.now.Add(2 * time.Second)
			}
			d.nextArm = d.now.Add(100 * time.Millisecond)
			if !d.now.Before(d.armedAt) {
				d.flags |= E3Armed
			}
		} else {
			d.nextArm = time.Time{}
		}
	} else {
		d.lastE2 = binary.LittleEndian.Uint16(p[6:8])
	}
	return len(p), nil
}

func (d *motorDevice) Read(p []byte) (int, error) {
	if d.wantDiag {
		d.diagReads++
		if d.diagReply != nil {
			return copy(p, d.diagReply), nil
		}
	}
	if d.block {
		<-d.closed
		return 0, io.EOF
	}
	if d.readErrors > 0 {
		d.readErrors--
		return 0, io.ErrClosedPipe
	}
	if d.last[0] == MagicE2 && d.e2ReadErr {
		return 0, io.ErrClosedPipe
	}
	s := [FrameSize]byte{MagicE3, I2CVersion}
	copy(s[2:8], d.last[2:8])
	s[8], s[9], s[11], s[13] = d.last[0], AckReceived, d.mode, d.flags|E3PhysicalEnable
	binary.LittleEndian.PutUint16(s[16:18], UnknownAge)
	binary.LittleEndian.PutUint16(s[18:20], d.lastE1)
	binary.LittleEndian.PutUint16(s[20:22], d.lastE2)
	s[22] = 0xff
	if d.reject.Load() && d.last[13]&E1ManualAxesValid != 0 {
		s[9], s[10] = AckRejected, 7
	}
	if d.last[0] == MagicE1 && d.rejectE1 != 0 {
		s[9], s[10] = AckRejected, d.rejectE1
	}
	if d.badSession {
		s[2] ^= 1
	}
	if d.badSeq {
		s[6] ^= 1
	}
	s[23] = crc8b(s[:23])
	return copy(p, s[:]), nil
}

func (d *motorDevice) Close() error { d.once.Do(func() { close(d.closed) }); return nil }

func TestMotorWorkerExpiresUnrefreshedInput(t *testing.T) {
	d := newMotorDevice(false)
	l, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	now := time.Now()
	l.Update(motorIntent{mode: ESPManual, epoch: 2, hold: true, axes: [4]float64{0, 0, .2, 0},
		manualDeadline: now.Add(300 * time.Millisecond), controlDeadline: now.Add(time.Second)})
	go l.Run(ctx)
	timer := time.NewTimer(time.Second)
	defer timer.Stop()
	seenHold := false
	for {
		select {
		case p := <-d.writes:
			if p[13]&E1ManualAxesValid != 0 {
				seenHold = true
			} else if seenHold {
				return
			}
		case <-timer.C:
			t.Fatal("motor input did not expire")
		}
	}
}

func TestMotorFaultRequiresReleaseBeforeHeldInputCanResume(t *testing.T) {
	d := newMotorDevice(false)
	l, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	now := time.Now()
	i := motorIntent{mode: ESPManual, epoch: 2, hold: true, axes: [4]float64{0, 0, .2, 0},
		manualDeadline: now.Add(300 * time.Millisecond), controlDeadline: now.Add(time.Second)}
	next := func() [FrameSize]byte {
		l.cycle(now)
		return <-d.writes
	}
	l.Update(i)
	next() // session synchronization
	d.reject.Store(true)
	if next()[13]&E1ManualAxesValid == 0 || !strings.Contains(l.Status(), "input_reset_required=true") {
		t.Fatal("rejection did not latch motor inhibition")
	}
	d.reject.Store(false)
	l.Update(i)
	if next()[13] != 0 {
		t.Fatal("held input automatically resumed after fault")
	}
	l.Update(motorIntent{mode: ESPManual, epoch: 2})
	l.Update(i)
	if next()[13]&E1ManualAxesValid == 0 {
		t.Fatal("new held input could not resume after release")
	}
}

func TestMotorOfflineProbeAndRecovery(t *testing.T) {
	for _, fault := range []string{"nack", "session", "sequence"} {
		t.Run(fault, func(t *testing.T) {
			d := newMotorDevice(false)
			l, err := newMotorLink(d)
			if err != nil {
				t.Fatal(err)
			}
			defer l.Close()
			d.offline.Store(fault == "nack")
			d.badSession, d.badSeq = fault == "session", fault == "sequence"
			now := time.Now()
			l.cycle(now)
			p := <-d.writes
			if p[12] != ESPPause || p[13] != E1SessionSync {
				t.Fatalf("unsafe probe %x", p)
			}
			op := "E3 read after E1"
			if fault == "nack" {
				op = "E1 write"
			}
			if st, status := l.snapshot(time.Now()); st != nil || status != "disconnected; last_error="+op+"; bus_errors=1" {
				t.Fatal("invalid transport treated as connected", st, status)
			}
			l.cycle(l.nextProbe.Add(-time.Millisecond))
			if len(d.writes) != 0 {
				t.Fatal("retried sooner than one second")
			}
			d.offline.Store(false)
			d.badSession, d.badSeq = false, false
			l.cycle(l.nextProbe)
			st, _ := l.snapshot(time.Now())
			if st == nil || !st.Connected || st.BusErrors != 1 || st.AckResult != "RECEIVED" || st.BatteryV != nil {
				t.Fatal("recovery status", st)
			}
		})
	}
}

func TestMotorE1ReadRetriesAndFailureThreshold(t *testing.T) {
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	now := time.Now()
	link.cycle(now)
	d.readErrors = 3
	link.cycle(now.Add(motorPeriod))
	if !link.synced || d.readErrors != 0 || link.busErrors != 0 || link.e1Failures != 0 {
		t.Fatal("transient reads did not recover on the fourth attempt")
	}

	for i := 1; i <= 4; i++ {
		d.readErrors = 4
		link.cycle(now.Add(time.Duration(i+1) * motorPeriod))
		if link.synced != (i <= 3) || link.nextProbe.IsZero() != (i <= 3) || link.e1Failures != i {
			t.Fatalf("unexpected sync or backoff after %d consecutive E1 failures", i)
		}
	}
}

func TestMotorManualE2FailuresKeepE1Authoritative(t *testing.T) {
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	now := time.Now()
	link.cycle(now)
	link.Update(motorIntent{mode: ESPManual, epoch: 2, guidance: true, controlDeadline: now.Add(time.Second)})
	_, guidance := normalize(guidanceFixture(t, "SEARCH", "balloon", "camera", nil, false), now)
	link.source = &Source{guidance: guidance}
	d.e2WriteErr = true
	link.cycle(now)
	d.e2WriteErr = false
	d.e2ReadErr = true
	link.cycle(now)
	st, _ := link.snapshot(time.Now())
	if !link.synced || !link.nextProbe.IsZero() || link.syncBarrier() != 0 ||
		st == nil || st.Mode != "manual" || st.AckMagic != "E1" || st.BusErrors != 2 {
		t.Fatal("E2 failures overrode working manual E1 status", st)
	}
}

func TestMotorUrgentSafetyBypassesProbeBackoff(t *testing.T) {
	for _, tc := range []struct {
		name   string
		intent motorIntent
		mode   uint8
		flags  uint8
	}{
		{"estop", motorIntent{mode: ESPEstop, epoch: 2, estopEpoch: 2}, ESPEstop, E1SessionSync},
		{"disarm", motorIntent{mode: ESPPause, epoch: 2, disarmEpoch: 2}, ESPPause, E1SessionSync | E1DisarmRequest},
	} {
		t.Run(tc.name, func(t *testing.T) {
			d := newMotorDevice(false)
			link, err := newMotorLink(d)
			if err != nil {
				t.Fatal(err)
			}
			defer link.Close()
			now := time.Now()
			d.offline.Store(true)
			link.cycle(now)
			<-d.writes
			d.flags = E3Armed
			link.Update(tc.intent)
			link.cycle(now.Add(time.Millisecond))
			select {
			case p := <-d.writes:
				if p[12] != tc.mode || p[13] != tc.flags || binary.LittleEndian.Uint32(p[8:12]) != 2 {
					t.Fatalf("wrong urgent E1: %x", p)
				}
			default:
				t.Fatal("urgent E1 waited for the next probe")
			}
			link.cycle(now.Add(2 * time.Millisecond))
			if len(d.writes) != 0 {
				t.Fatal("same request bypassed the backoff again")
			}
			d.offline.Store(false)
			link.cycle(link.nextProbe)
			st, _ := link.snapshot(time.Now())
			if st == nil || st.Armed || st.EstopLatched != (tc.mode == ESPEstop) {
				t.Fatal("probe did not retry the pending safety action", st)
			}
		})
	}
}

func TestMotorDisarmDoesNotConsumeNewerResumeEpoch(t *testing.T) {
	for _, loseAck := range []bool{false, true} {
		t.Run(map[bool]string{false: "queued_disarm", true: "lost_disarm_ack"}[loseAck], func(t *testing.T) {
			s := NewServer(&recording{ok: true}, nil)
			d := newMotorDevice(false)
			d.checkEpoch = true
			link, err := newMotorLink(d)
			if err != nil {
				t.Fatal(err)
			}
			defer link.Close()
			s.Motor = link
			id := activate(t, s, 0)
			cycle := func() [FrameSize]byte {
				t.Helper()
				link.cycle(time.Now())
				select {
				case out := <-d.writes:
					return out
				default:
					t.Fatal("missing E1")
					return [FrameSize]byte{}
				}
			}
			safety := func(seq uint64, action string) {
				t.Helper()
				out := s.Handle(packet(protocol.Safety, id, seq, seq, protocol.SafetyPayload{Action: action, Epoch: s.epoch}), addr, seq)
				var r protocol.Receipt
				if out == nil || protocol.DecodeJSON(out.Payload, &r) != nil || r.Status != protocol.StatusQueued {
					t.Fatalf("%s failed: %+v", action, r)
				}
			}
			cycle()
			safety(1, "resume")
			cycle()
			d.flags |= E3Armed
			safety(2, "disarm")
			disarmEpoch := s.epoch
			if loseAck {
				d.readErrors = 4
				cycle()
			}
			safety(3, "resume")
			disarm := cycle()
			if disarm[12] != ESPManual || disarm[13] != E1DisarmRequest ||
				binary.LittleEndian.Uint32(disarm[8:12]) != uint32(disarmEpoch) || link.disarmAck != disarmEpoch {
				t.Fatalf("Disarm consumed Resume's epoch or remained pending: %x, ack %d", disarm, link.disarmAck)
			}
			resume := cycle()
			st, _ := link.snapshot(time.Now())
			if binary.LittleEndian.Uint32(resume[8:12]) != uint32(s.epoch) ||
				st == nil || st.Mode != "manual" || st.Armed || d.rejectE1 != 0 {
				t.Fatalf("Resume did not leave PAUSE disarmed: %x, %+v", resume, st)
			}
		})
	}
}
func TestBlockedMotorCannotBlockUDPOrServerShutdown(t *testing.T) {
	d := newMotorDevice(true)
	l, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer l.Close()
	conn, err := Listen("127.0.0.1", 0)
	if err != nil {
		t.Fatal(err)
	}
	defer conn.Close()
	server := NewServer(&recording{ok: true}, nil)
	server.Motor = l
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()
	done := make(chan error, 1)
	key := make([]byte, 32)
	go func() { done <- server.Serve(ctx, conn, key) }()
	client, err := net.DialUDP("udp", nil, conn.LocalAddr().(*net.UDPAddr))
	if err != nil {
		t.Fatal(err)
	}
	defer client.Close()
	exchange := func(p protocol.Packet) protocol.Packet {
		t.Helper()
		wire, err := protocol.Marshal(key, p)
		if err != nil {
			t.Fatal(err)
		}
		client.SetDeadline(time.Now().Add(time.Second))
		if _, err = client.Write(wire); err != nil {
			t.Fatal(err)
		}
		b := make([]byte, protocol.MaxDatagram+1)
		n, err := client.Read(b)
		if err != nil {
			t.Fatal(err)
		}
		out, err := protocol.Unmarshal(key, b[:n])
		if err != nil {
			t.Fatal(err)
		}
		return out
	}
	select {
	case <-d.writes:
	case <-time.After(time.Second):
		t.Fatal("motor worker not started")
	}
	w := exchange(packet(protocol.Hello, protocol.SessionID{}, 0, 0, protocol.HelloPayload{Nonce: "01010101010101010101010101010101"}))
	p := exchange(packet(protocol.Poll, w.Session, 1, w.TickMS, protocol.PollPayload{}))
	ack := exchange(packet(protocol.Safety, w.Session, 1, p.TickMS, protocol.SafetyPayload{Action: "estop", Epoch: 1}))
	var receipt protocol.Receipt
	if protocol.DecodeJSON(ack.Payload, &receipt) != nil || !receipt.BenchEstop {
		t.Fatal("blocked I2C prevented E-stop", receipt)
	}
	cancel()
	select {
	case err := <-done:
		if err != nil {
			t.Fatal(err)
		}
	case <-time.After(time.Second):
		t.Fatal("blocked I2C prevented shutdown")
	}
}

func TestMotorV2RoundTripWithPiStateMachine(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 0)
	var sequences [protocol.ModeAck + 1]uint64
	sequences[protocol.Poll] = 1
	send := func(kind protocol.Kind, now uint64, v any) protocol.Packet {
		t.Helper()
		sequences[kind]++
		out := s.Handle(packet(kind, id, sequences[kind], now, v), addr, now)
		if out == nil {
			t.Fatalf("no response to %v at %d", kind, now)
		}
		return *out
	}
	receipt := func(kind protocol.Kind, now uint64, v any) protocol.Receipt {
		t.Helper()
		p := send(kind, now, v)
		var r protocol.Receipt
		if err := protocol.DecodeJSON(p.Payload, &r); err != nil || r.Status != protocol.StatusQueued {
			t.Fatalf("receipt %v: %+v, %v", kind, r, err)
		}
		return r
	}
	safety := func(action string, now uint64) protocol.Receipt {
		return receipt(protocol.Safety, now, protocol.SafetyPayload{Action: action, Epoch: s.epoch})
	}
	cycle := func(now uint64, mode, flags uint8) [FrameSize]byte {
		t.Helper()
		s.Advance(now)
		d.now = s.start.Add(time.Duration(now) * time.Millisecond)
		link.cycle(d.now)
		select {
		case e1 := <-d.writes:
			if e1[12] != mode || e1[13] != flags || e1[0] != MagicE1 {
				t.Fatalf("E1 at %d: want mode=%d flags=%#x, got %x", now, mode, flags, e1)
			}
			return e1
		default:
			t.Fatal("no E1")
			return [FrameSize]byte{}
		}
	}

	if s.epoch != 1 || !s.paused || s.mode != "manual" {
		t.Fatal("unsafe startup")
	}
	cycle(0, ESPPause, E1SessionSync)
	safety("resume", 10)
	cycle(10, ESPManual, 0)
	source := &Source{}
	link.source = source
	for now := uint64(20); now <= 2020; now += 50 {
		r := receipt(protocol.Manual, now, protocol.ManualPayload{Epoch: s.epoch, Hold: true, ArmHold: true})
		e1 := cycle(now, ESPManual, E1ArmHold|E1Deadman|E1ManualAxesValid)
		if r.Applied || e1[14] != 28 || binary.LittleEndian.Uint64(e1[15:23]) != 0 {
			t.Fatal("incorrect arm hold lease or receipt", r, e1)
		}
	}
	if st, _ := link.snapshot(time.Now()); st == nil || !st.Armed {
		t.Fatal("2-second neutral arm hold did not reach the fake ESP32", st)
	}
	receipt(protocol.Manual, 2030, protocol.ManualPayload{Epoch: s.epoch, Hold: true, Up: .5})
	e1 := cycle(2035, ESPManual, E1Deadman|E1ManualAxesValid)
	if e1[14] != 27 || int16(binary.LittleEndian.Uint16(e1[19:21])) != 500 {
		t.Fatal("manual lease or axes", e1)
	}
	receipt(protocol.Manual, 2040, protocol.ManualPayload{Epoch: s.epoch})
	previousEpoch := s.epoch
	mode := receipt(protocol.Mode, 2050, protocol.ModePayload{Mode: "auto", Epoch: s.epoch})
	if mode.Epoch != previousEpoch+1 || s.telemetry(2050).AutoActive {
		t.Fatal("AUTO did not wait for consent", mode)
	}
	e1 = cycle(2050, ESPManual, 0)
	if binary.LittleEndian.Uint32(e1[8:12]) != uint32(previousEpoch) {
		t.Fatal("AUTO epoch sent before consent")
	}
	poll := send(protocol.Poll, 2060, protocol.PollPayload{AutoEpoch: &mode.Epoch})
	var telemetry protocol.Telemetry
	if err := protocol.DecodeJSON(poll.Payload, &telemetry); err != nil || telemetry.AutoActive ||
		!telemetry.ESPConnected || telemetry.ESPStatus == nil || telemetry.BenchOnly || telemetry.Applied {
		t.Fatal("AUTO confirmed before the controller", telemetry, err)
	}
	_, source.guidance = normalize(guidanceFixture(t, "SEARCH", "balloon", "camera", nil, false), time.Now())
	e1 = cycle(2060, ESPAuto, 0)
	e2 := <-d.writes
	if e2[0] != MagicE2 || e2[8] != 'V' || e2[13] != byte(mode.Epoch) || e2[23] != crc8b(e2[:23]) ||
		binary.LittleEndian.Uint32(e1[2:6]) != binary.LittleEndian.Uint32(e2[2:6]) {
		t.Fatal("AUTO guidance frame", e2)
	}
	if !s.telemetry(2060).AutoActive {
		t.Fatal("controller AUTO did not confirm the consented mode")
	}
	source.guidance = GuidanceSnapshot{}
	takeover := receipt(protocol.Manual, 2070, protocol.ManualPayload{Epoch: mode.Epoch, Hold: true, Forward: -.2})
	e1 = cycle(2070, ESPManual, E1Deadman|E1ManualAxesValid)
	if takeover.Mode != "manual" || takeover.Epoch != mode.Epoch+1 || s.telemetry(2070).AutoActive ||
		int16(binary.LittleEndian.Uint16(e1[15:17])) != -200 {
		t.Fatal("manual takeover", takeover, e1)
	}
	safety("pause", 2080)
	cycle(2080, ESPPause, 0)
	safety("estop", 2090)
	safety("reset", 2100)
	cycle(2100, ESPEstop, 0) // The reset cannot replace an unsent E-stop.
	cycle(2150, ESPPause, E1ResetEstop)
	st, _ := link.snapshot(time.Now())
	if st == nil || st.EstopLatched {
		t.Fatal("reset failed to clear controller latch", st)
	}
	safety("disarm", 2160)
	cycle(2160, ESPPause, E1DisarmRequest)
	if !s.paused || s.mode != "manual" {
		t.Fatal("disarm released inhibition")
	}
}

func TestMotorHotAttachRequiresResumeFromControllerSyncPause(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 1)
	d.offline.Store(true)
	link.cycle(time.Now())
	<-d.writes
	out := s.Handle(packet(protocol.Safety, id, 1, 10, protocol.SafetyPayload{Action: "resume", Epoch: 1}), addr, 10)
	var receipt protocol.Receipt
	if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || receipt.Status != protocol.StatusQueued || s.paused {
		t.Fatal("bench Resume", receipt)
	}
	if offline := s.telemetry(10); !offline.BenchOnly || offline.ESPConnected || offline.ESPStatus != nil ||
		offline.ControllerStatus != "disconnected; last_error=E1 write; bus_errors=1" {
		t.Fatal("offline telemetry", offline)
	}
	d.offline.Store(false)
	link.cycle(link.nextProbe)
	e1 := <-d.writes
	if e1[12] != ESPPause || e1[13] != E1SessionSync {
		t.Fatal("reattachment probe attempted motion", e1)
	}
	s.Advance(1020)
	if online := s.telemetry(1020); online.BenchOnly || !online.ESPConnected || !online.BenchPaused ||
		online.ESPStatus == nil || online.ESPStatus.Mode != "pause" || s.epoch != receipt.Epoch+1 {
		t.Fatal("controller sync pause not reported", online)
	}
	out = s.Handle(packet(protocol.Safety, id, 2, 1030, protocol.SafetyPayload{Action: "resume", Epoch: s.epoch}), addr, 1030)
	if out == nil || protocol.DecodeJSON(out.Payload, &receipt) != nil || receipt.Status != protocol.StatusQueued || s.paused {
		t.Fatal("explicit Resume after attachment", receipt)
	}
	link.cycle(s.start.Add(1030 * time.Millisecond))
	e1 = <-d.writes
	if e1[12] != ESPManual || e1[13] != 0 || binary.LittleEndian.Uint32(e1[8:12]) != uint32(receipt.Epoch) {
		t.Fatal("Resume did not advance the controller epoch neutrally", e1)
	}
}

func TestMotorControllerPausePausesServer(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	d := newMotorDevice(false)
	d.checkEpoch = true
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 0)
	cycle := func() {
		t.Helper()
		link.cycle(time.Now())
		select {
		case <-d.writes:
		default:
			t.Fatal("missing E1")
		}
	}
	resume := func(seq uint64) {
		t.Helper()
		out := s.Handle(packet(protocol.Safety, id, seq, seq, protocol.SafetyPayload{Action: "resume", Epoch: s.epoch}), addr, seq)
		var r protocol.Receipt
		if out == nil || protocol.DecodeJSON(out.Payload, &r) != nil || r.Status != protocol.StatusQueued {
			t.Fatalf("resume failed: %+v", r)
		}
	}
	cycle()
	resume(1)
	cycle()
	s.Advance(2)
	if s.paused || d.rejectE1 != 0 || d.mode != ESPManual {
		t.Fatalf("resume did not reach MANUAL: paused=%v reject=%d mode=%d", s.paused, d.rejectE1, d.mode)
	}

	// ESP32 E1-silence failsafe: it latches PAUSE at the current epoch.
	d.mode, d.pauseEpoch = ESPPause, uint32(s.epoch)
	cycle()
	if d.rejectE1 != rejectControllerGate || link.pauseBarrier() != s.epoch {
		t.Fatalf("gated frame did not set the pause barrier: reject=%d barrier=%d epoch=%d", d.rejectE1, link.pauseBarrier(), s.epoch)
	}
	s.Advance(3)
	if !s.paused || s.manual.Reason != "controller_paused" {
		t.Fatalf("server stayed live under a controller PAUSE: paused=%v reason=%q", s.paused, s.manual.Reason)
	}

	resume(4)
	cycle()
	s.Advance(5)
	if s.paused || d.rejectE1 != 0 || d.mode != ESPManual {
		t.Fatalf("Resume did not clear the controller PAUSE: paused=%v reject=%d mode=%d", s.paused, d.rejectE1, d.mode)
	}
}

func TestMotorV2ManualFanRoundTrip(t *testing.T) {
	s := NewServer(&recording{ok: true}, nil)
	d := newMotorDevice(false)
	link, err := newMotorLink(d)
	if err != nil {
		t.Fatal(err)
	}
	defer link.Close()
	s.Motor = link
	id := activate(t, s, 0)
	cycle := func(now uint64) [FrameSize]byte {
		t.Helper()
		s.Advance(now)
		d.now = s.start.Add(time.Duration(now) * time.Millisecond)
		link.cycle(d.now)
		return <-d.writes
	}
	cycle(0)
	s.Handle(packet(protocol.Safety, id, 1, 10, protocol.SafetyPayload{Action: "resume", Epoch: s.epoch}), addr, 10)
	cycle(10)

	out := s.Handle(packet(protocol.Manual, id, 1, 20, protocol.ManualPayload{Epoch: s.epoch, Hold: true, Fan: "suction"}), addr, 20)
	var r protocol.Receipt
	if out == nil || protocol.DecodeJSON(out.Payload, &r) != nil || r.Status != protocol.StatusQueued {
		t.Fatalf("suction receipt failed: %+v", r)
	}
	e1 := cycle(20)
	if e1[13]&(E1Deadman|E1ManualAxesValid|E1FanMask) != E1Deadman|E1ManualAxesValid|E1FanSuction {
		t.Fatalf("expected E1FanSuction, got flags=%#x", e1[13])
	}

	s.Handle(packet(protocol.Manual, id, 2, 40, protocol.ManualPayload{Epoch: s.epoch, Hold: true, Fan: "blow"}), addr, 40)
	e1 = cycle(40)
	if e1[13]&(E1Deadman|E1ManualAxesValid|E1FanMask) != E1Deadman|E1ManualAxesValid|E1FanBlow {
		t.Fatalf("expected E1FanBlow, got flags=%#x", e1[13])
	}

	// Invalid fan mode is silently dropped at protocol validation.
	out = s.Handle(packet(protocol.Manual, id, 3, 60, protocol.ManualPayload{Epoch: s.epoch, Hold: true, Fan: "turbo"}), addr, 60)
	if out != nil {
		t.Fatalf("expected silent drop for bogus fan mode, got %+v", out)
	}

	// Releasing deadman clears fan flags.
	s.Handle(packet(protocol.Manual, id, 4, 80, protocol.ManualPayload{Epoch: s.epoch, Hold: false}), addr, 80)
	e1 = cycle(80)
	if e1[13]&E1FanMask != 0 {
		t.Fatalf("expected fan flags cleared on release, got flags=%#x", e1[13])
	}
}
