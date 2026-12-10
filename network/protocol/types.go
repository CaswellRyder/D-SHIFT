// Package protocol defines the authenticated Go ground link.
package protocol

import "encoding/json"

const (
	Version                 = 5
	HeaderSize              = 40
	TagSize                 = 32
	MaxDatagram             = 1440 // Leave room for UDP and IPv6 on a 1500-byte link.
	MaxPayload              = MaxDatagram - HeaderSize - TagSize
	MaxSequence      uint64 = 1<<63 - 1
	FreshMS          uint64 = 300
	ManualTimeoutMS  uint64 = 300
	SessionTimeoutMS uint64 = 2000
)

type Kind byte

const (
	Hello Kind = iota + 1
	Welcome
	Poll
	TelemetryReply
	Manual
	ManualAck
	Mission
	MissionAck
	Safety
	SafetyAck
	Mode
	ModeAck
)

type SessionID [16]byte

const (
	StatusQueued   = "QUEUED_BENCH"
	StatusBusy     = "BUSY"
	StatusRejected = "REJECTED"
)

type Packet struct {
	Kind     Kind
	Sequence uint64
	Session  SessionID
	TickMS   uint64
	Payload  json.RawMessage
}

type HelloPayload struct {
	Nonce string `json:"nonce"`
}
type WelcomePayload struct {
	Nonce     string `json:"nonce"`
	BenchOnly bool   `json:"bench_only"`
	Applied   bool   `json:"applied"`
}
type SafetyPayload struct {
	Action string `json:"action"`
	Epoch  uint64 `json:"epoch"`
}
type PollPayload struct {
	AutoEpoch *uint64 `json:"auto_epoch"`
}
type ModePayload struct {
	Mode  string `json:"mode"`
	Epoch uint64 `json:"epoch"`
}
type ManualPayload struct {
	Epoch   uint64  `json:"epoch,omitempty"`
	Forward float64 `json:"forward"`
	Right   float64 `json:"right"`
	Up      float64 `json:"up"`
	Yaw     float64 `json:"yaw"`
	Hold    bool    `json:"hold"`
	ArmHold bool    `json:"arm_hold,omitempty"`
	Fan     string  `json:"fan,omitempty"`
}
type MissionPayload struct {
	Epoch uint64 `json:"epoch,omitempty"`
	Op    uint8  `json:"op"`
	Args  string `json:"args"`
}
type Receipt struct {
	Mode        string `json:"mode,omitempty"`
	BenchPaused bool   `json:"bench_paused"`
	Epoch       uint64 `json:"epoch"`
	BenchEstop  bool   `json:"bench_estop"`
	Status      string `json:"status"`
	Code        string `json:"code,omitempty"`
	Digest      string `json:"digest"`
	BenchOnly   bool   `json:"bench_only"`
	Applied     bool   `json:"applied"`
}
type ManualState struct {
	Received    bool        `json:"received"`
	Sequence    uint64      `json:"seq"`
	Hold        bool        `json:"hold"`
	Axes        *[4]float64 `json:"axes"`
	AgeMS       *uint64     `json:"age_ms"`
	ExpiresInMS *uint64     `json:"expires_in_ms"`
	Reason      string      `json:"reason,omitempty"`
}
type MissionState struct {
	Sequence uint64 `json:"seq"`
	Status   string `json:"status"`
}
type Target struct {
	Label   string      `json:"label"`
	Score   *float64    `json:"score"`
	Box     *[4]float64 `json:"box"`
	BodyM   *[3]float64 `json:"body_m"`
	YawDeg  *float64    `json:"yaw_deg"`
	ElevM   *float64    `json:"elev_m"`
	TravelM *float64    `json:"travel_m"`
	AgeMS   *float64    `json:"age_ms"`
}
type Vision struct {
	Source             string   `json:"source"`
	Ready              bool     `json:"ready"`
	AgeMS              *float64 `json:"age_ms"`
	FrameSequence      *uint64  `json:"frame"`
	Phase              *string  `json:"phase"`
	GoalColor          *string  `json:"goal"`
	Intent             *string  `json:"intent"`
	Fan                *bool    `json:"fan,omitempty"`
	Target             *Target  `json:"target"`
	Avoid              *Target  `json:"avoid"`
	FPS                *float64 `json:"fps"`
	LensCalibrated     *bool    `json:"lens_calibrated"`
	MountCalibrated    *bool    `json:"mount_calibrated"`
	MountPoseEstimated *bool    `json:"mount_pose_estimated,omitempty"`
	RangeQualified     bool     `json:"range_qualified"`
	Error              string   `json:"error,omitempty"`
}
type ESPStatus struct {
	Connected        bool     `json:"connected"`
	AgeMS            uint64   `json:"age_ms"`
	Mode             string   `json:"mode"`
	Owner            string   `json:"owner"`
	Armed            bool     `json:"armed"`
	Failsafe         bool     `json:"failsafe"`
	EstopLatched     bool     `json:"estop_latched"`
	ManualFresh      bool     `json:"manual_fresh"`
	VisionFresh      bool     `json:"vision_fresh"`
	FanActive        bool     `json:"fan_active"`
	PhysicalEnable   bool     `json:"physical_enable"`
	NeedsSwitchCycle bool     `json:"needs_switch_cycle"`
	E1AgeMS          *uint16  `json:"e1_age_ms"`
	E2AgeMS          *uint16  `json:"e2_age_ms"`
	LastE1Seq        uint16   `json:"last_e1_seq"`
	LastE2Seq        uint16   `json:"last_e2_seq"`
	AckMagic         string   `json:"ack_magic"`
	AckSeq           uint16   `json:"ack_seq"`
	AckResult        string   `json:"ack_result"`
	RejectReason     string   `json:"reject_reason"`
	BatteryV         *float64 `json:"battery_v"`
	BusErrors        uint64   `json:"bus_errors"`
	LastError        string   `json:"last_error"`
	Diag             *ESPDiag `json:"diag,omitempty"`
}

type ESPDiag struct {
	OK       bool        `json:"ok"`
	AgeMS    uint64      `json:"age"`
	Rev      uint8       `json:"rev"`
	Build    string      `json:"build"`
	Airframe string      `json:"air"`
	ESC      string      `json:"esc"`
	Ready    bool        `json:"rdy"`
	HWFault  bool        `json:"hwf"`
	IMU      string      `json:"imu"`
	IMUFresh bool        `json:"imu_ok"`
	GPR      *[3]float64 `json:"gpr"`
	Motors   [4]int16    `json:"m"`
	ArmMS    uint16      `json:"arm_ms"`
	Arming   bool        `json:"arming"`
	Release  bool        `json:"release"`
	Stopping bool        `json:"stop"`
	UptimeS  uint16      `json:"up"`
	Errors   uint64      `json:"err"`
}

type unsupportedESPDiag struct {
	OK     bool   `json:"ok"`
	Errors uint64 `json:"err"`
}

func (d ESPDiag) MarshalJSON() ([]byte, error) {
	if !d.OK {
		return json.Marshal(unsupportedESPDiag{Errors: d.Errors})
	}
	type wire ESPDiag
	return json.Marshal(wire(d))
}

type Telemetry struct {
	Mode             string        `json:"mode"`
	AutoActive       bool          `json:"auto_active"`
	ESPConnected     bool          `json:"esp_connected"`
	ESPStatus        *ESPStatus    `json:"esp_status"`
	BenchPaused      bool          `json:"bench_paused"`
	BenchEstop       bool          `json:"bench_estop"`
	ControlEpoch     uint64        `json:"control_epoch"`
	BenchOnly        bool          `json:"bench_only"`
	Applied          bool          `json:"applied"`
	Vision           Vision        `json:"vision"`
	Manual           ManualState   `json:"manual"`
	Mission          *MissionState `json:"mission"`
	JournalOK        bool          `json:"journal_ok"`
	CPUTempC         *float64      `json:"cpu_temp_c"`
	ControllerStatus string        `json:"controller_status"`
	BatteryV         *float64      `json:"battery_v"`
	IMU              *[3]float64   `json:"imu"`
}
