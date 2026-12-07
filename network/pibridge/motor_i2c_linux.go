//go:build linux

package pibridge

import (
	"errors"
	"fmt"
	"os"
	"syscall"
)

const (
	i2cRetries = 0x0701
	i2cTimeout = 0x0702
	i2cSlave   = 0x0703
)

func OpenMotorLink(bus int, addr uint8) (*MotorLink, error) {
	if bus < 0 || bus > 32 || addr < 0x08 || addr > 0x77 {
		return nil, errors.New("invalid I2C parameters")
	}
	f, err := os.OpenFile(fmt.Sprintf("/dev/i2c-%d", bus), os.O_RDWR|syscall.O_CLOEXEC, 0)
	if err != nil {
		return nil, err
	}
	for _, setting := range [][2]uintptr{{i2cSlave, uintptr(addr)}, {i2cRetries, 0}, {i2cTimeout, 1}} {
		if _, _, errno := syscall.Syscall(syscall.SYS_IOCTL, f.Fd(), setting[0], setting[1]); errno != 0 {
			f.Close()
			return nil, fmt.Errorf("I2C ioctl %#x: %w", setting[0], errno)
		}
	}
	link, err := newMotorLink(f)
	if err != nil {
		f.Close()
		return nil, err
	}
	link.readSettle = motorDefaultReadSettle
	return link, nil
}
