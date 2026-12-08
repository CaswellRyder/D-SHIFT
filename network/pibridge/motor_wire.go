package pibridge

import (
	"encoding/binary"
	"errors"

	"dtr.local/link/protocol"
)

const (
	FrameSize     = 24
	I2CVersion    = 2
	MagicE1       = 0xE1
	MagicE2       = 0xE2
	MagicE3       = 0xE3
	MagicE4       = 0xE4
	MagicE5       = 0xE5
	diagRevision  = 1
	UnknownAge    = 0xFFFF
	UnknownSigned = -32768
	UnknownLost   = 0xFF
)

const (
	e5DryRun uint8 = 1 << iota
	e5Airframe4Fan
	e5ESC3D
	e5OutputsReady
	e5HWFault
	e5IMUEnabled
)

const (
	e5ArmHolding uint8 = 1 << iota
	e5NeedArmRelease
	e5Stopping
	e5IMUFresh
)

const (
	ESPEstop uint8 = iota
	ESPPause
	ESPManual
	ESPAuto
	ESPFailsafe
)

const (
	E1Deadman uint8 = 1 << iota
	E1ManualAxesValid
	E1ResetEstop
	E1SessionSync
	E1ArmHold
	E1DisarmRequest
	E1FanSuction
	E1FanBlow
)

const E1FanMask = E1FanSuction | E1FanBlow

const (
	E2YawValid uint8 = 1 << iota
	E2ElevValid
	E2TravelValid
	E2FanRequested
	E2FollowFresh
	E2EndOfScript
	E2SearchRight
	E2SearchLeft
)

const (
	E3Armed uint8 = 1 << iota
	E3Failsafe
	E3EstopLatched
	E3ManualFresh
	E3VisionFresh
	E3FanActive
	E3PhysicalEnable
	E3NeedsSwitchCycle
)

const (
	AckNone uint8 = iota
	AckReceived
	AckApplied
	AckShadowLogged
	AckRejected
)

const (
	rejectSession        uint8 = 6
	rejectControllerGate uint8 = 7
	rejectEpoch          uint8 = 8
)

type E1 struct {
	Session      uint32
	Seq          uint16
	ControlEpoch uint32
	Mode         uint8
	Flags        uint8
	TTL10MS      uint8
	Axes         [4]int16 // forward, right, up, yaw
}

type E2 struct {
	Session         uint32
	Seq             uint16
	Source          uint8
	Cmd             uint8
	Phase           uint8
	Label           uint8
	Flags           uint8
	ControlEpochLow uint8
	YawCD           int16
	ElevCM          int16
	TravelCM        uint16
	AgeMS           uint16
	Lost100MS       uint8
}

type E3 struct {
	Session      uint32
	AckSeq       uint16
	AckMagic     uint8
	AckResult    uint8
	RejectReason uint8
	Mode         uint8
	Owner        uint8
	Flags        uint8
	E1AgeMS      uint16
	E2AgeMS      uint16
	LastE1Seq    uint16
	LastE2Seq    uint16
	BatteryDV    uint8
}

var errI2CFrame = errors.New("invalid ESP32 I2C v2 frame")

func crc8b(b []byte) byte {
	var crc byte
	for _, v := range b {
		crc ^= v
		for i := 0; i < 8; i++ {
			if crc&0x80 != 0 {
				crc = (crc << 1) ^ 7
			} else {
				crc <<= 1
			}
		}
	}
	return crc
}

func i2cHeader(magic byte, session uint32, seq uint16) [FrameSize]byte {
	p := [FrameSize]byte{magic, I2CVersion}
	binary.LittleEndian.PutUint32(p[2:6], session)
	binary.LittleEndian.PutUint16(p[6:8], seq)
	return p
}

func EncodeE1(e E1) ([FrameSize]byte, error) {
	var empty [FrameSize]byte
	const known = E1Deadman | E1ManualAxesValid | E1ResetEstop | E1SessionSync | E1ArmHold | E1DisarmRequest | E1FanSuction | E1FanBlow
	valid := e.Flags&E1ManualAxesValid != 0
	fanFlags := e.Flags & E1FanMask
	if e.Session == 0 || e.Mode > ESPAuto || e.Flags & ^known != 0 ||
		fanFlags == E1FanMask ||
		(fanFlags != 0 && (e.Flags&E1Deadman == 0 || e.Mode != ESPManual || e.Flags&E1ArmHold != 0 || e.Flags&E1DisarmRequest != 0)) ||
		(e.Flags&E1ResetEstop != 0 && e.Mode != ESPPause) ||
		(e.Flags&E1SessionSync != 0 && e.Mode > ESPPause) ||
		(valid && (e.TTL10MS == 0 || e.TTL10MS > 30)) ||
		(!valid && (e.TTL10MS != 0 || e.Axes != [4]int16{})) ||
		(e.Flags&E1ArmHold != 0 && (e.Flags&E1Deadman == 0 || e.Axes != [4]int16{} || e.Flags&E1DisarmRequest != 0)) {
		return empty, errI2CFrame
	}
	for _, axis := range e.Axes {
		if axis < -1000 || axis > 1000 {
			return empty, errI2CFrame
		}
	}
	p := i2cHeader(MagicE1, e.Session, e.Seq)
	binary.LittleEndian.PutUint32(p[8:12], e.ControlEpoch)
	p[12], p[13], p[14] = e.Mode, e.Flags, e.TTL10MS
	for i, axis := range e.Axes {
		binary.LittleEndian.PutUint16(p[15+2*i:17+2*i], uint16(axis))
	}
	p[23] = crc8b(p[:23])
	return p, nil
}

func EncodeE2(e E2) ([FrameSize]byte, error) {
	if e.Session == 0 || (e.Source != 'V' && e.Source != 'S') || e.Cmd > 5 || e.Phase > 2 ||
		(e.Label > 7 && e.Label != 0xFF) || (e.Source != 'S' && e.Flags&E2EndOfScript != 0) ||
		e.Flags&(E2SearchLeft|E2SearchRight) == E2SearchLeft|E2SearchRight ||
		(e.Flags&E2YawValid != 0) == (e.YawCD == UnknownSigned) ||
		(e.Flags&E2ElevValid != 0) == (e.ElevCM == UnknownSigned) ||
		(e.Flags&E2TravelValid != 0) == (e.TravelCM == UnknownAge) {
		return [FrameSize]byte{}, errI2CFrame
	}
	p := i2cHeader(MagicE2, e.Session, e.Seq)
	p[8], p[9], p[10], p[11] = e.Source, e.Cmd, e.Phase, e.Label
	p[12], p[13] = e.Flags, e.ControlEpochLow
	binary.LittleEndian.PutUint16(p[14:16], uint16(e.YawCD))
	binary.LittleEndian.PutUint16(p[16:18], uint16(e.ElevCM))
	binary.LittleEndian.PutUint16(p[18:20], e.TravelCM)
	binary.LittleEndian.PutUint16(p[20:22], e.AgeMS)
	p[22] = e.Lost100MS
	p[23] = crc8b(p[:23])
	return p, nil
}

func DecodeE3(p []byte) (E3, error) {
	if len(p) != FrameSize || p[0] != MagicE3 || p[1] != I2CVersion || p[23] != crc8b(p[:23]) {
		return E3{}, errI2CFrame
	}
	ackMagic, result, reason := p[8], p[9], p[10]
	if result > AckRejected || reason > 9 || (result == AckRejected) != (reason != 0) ||
		(result == AckNone && ackMagic != 0) ||
		(result != AckNone && ackMagic != MagicE1 && ackMagic != MagicE2) ||
		p[11] > ESPFailsafe || p[12] > 3 {
		return E3{}, errI2CFrame
	}
	return E3{
		Session: binary.LittleEndian.Uint32(p[2:6]), AckSeq: binary.LittleEndian.Uint16(p[6:8]),
		AckMagic: ackMagic, AckResult: result, RejectReason: reason, Mode: p[11], Owner: p[12], Flags: p[13],
		E1AgeMS: binary.LittleEndian.Uint16(p[14:16]), E2AgeMS: binary.LittleEndian.Uint16(p[16:18]),
		LastE1Seq: binary.LittleEndian.Uint16(p[18:20]), LastE2Seq: binary.LittleEndian.Uint16(p[20:22]),
		BatteryDV: p[22],
	}, nil
}

func EncodeE4() [FrameSize]byte {
	p := [FrameSize]byte{MagicE4, I2CVersion}
	p[23] = crc8b(p[:23])
	return p
}

func DecodeE5(p []byte) (protocol.ESPDiag, error) {
	imuStates := [...]string{"off", "probe", "cfg", "init", "ok", "retry"}
	if len(p) != FrameSize || p[0] != MagicE5 || p[1] != I2CVersion || p[2] != diagRevision ||
		p[23] != crc8b(p[:23]) || int(p[5]) >= len(imuStates) {
		return protocol.ESPDiag{}, errI2CFrame
	}
	build, state := p[3], p[4]
	d := protocol.ESPDiag{
		OK: true, Rev: p[2], Build: "flight", Airframe: "legacy", ESC: "1d", IMU: imuStates[p[5]],
		Ready: build&e5OutputsReady != 0, HWFault: build&e5HWFault != 0, IMUFresh: state&e5IMUFresh != 0,
		Arming: state&e5ArmHolding != 0, Release: state&e5NeedArmRelease != 0, Stopping: state&e5Stopping != 0,
		ArmMS: uint16(p[20]) * 10, UptimeS: binary.LittleEndian.Uint16(p[21:23]),
	}
	if build&e5DryRun != 0 {
		d.Build = "dry_run"
	}
	if build&e5Airframe4Fan != 0 {
		d.Airframe = "4fan"
	}
	if build&e5ESC3D != 0 {
		d.ESC = "3d"
	}
	if build&e5IMUEnabled == 0 {
		d.IMU = "disabled"
	}
	gz := int16(binary.LittleEndian.Uint16(p[6:8]))
	pitch := int16(binary.LittleEndian.Uint16(p[8:10]))
	roll := int16(binary.LittleEndian.Uint16(p[10:12]))
	if gz != UnknownSigned && pitch != UnknownSigned && roll != UnknownSigned {
		d.GPR = &[3]float64{float64(gz) / 10, float64(pitch) / 10, float64(roll) / 10}
	}
	for i := range d.Motors {
		d.Motors[i] = int16(binary.LittleEndian.Uint16(p[12+2*i : 14+2*i]))
	}
	return d, nil
}
