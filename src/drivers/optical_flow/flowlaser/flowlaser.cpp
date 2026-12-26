/****************************************************************************
 *
 *   Copyright (c) 2019-2022 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/


/**
 * @file flowlaser.cpp
 *
 * Driver for the custom flow_laser serial optical flow module
 * (STM32G031 + PMW3901MB flow + VL53L1X rangefinder).
 *
 * Fixed length frame (36 bytes, little-endian):
 *
 *   [0]      0xAA        sync1
 *   [1]      0x55        sync2
 *   [2]      len = 33    CRC coverage length
 *   [3]      seq         frame sequence (wraps)
 *   [4..11]  time_us     u64, module time since boot (unused here)
 *   [12..15] integ_us    u32, integration timespan
 *   [16..19] flow_x_rad  f32, integrated flow X (radians, body frame)
 *   [20..23] flow_y_rad  f32, integrated flow Y (radians, body frame)
 *   [24..27] distance_m  f32, ground distance (negative = unknown)
 *   [28]     quality     u8, 0..255
 *   [29]     status      u8, VL53L1X RangeStatus (255 = rangefinder stale)
 *   [30]     valid       u8, 0 = no motion, 1 = ok, 2 = rejected
 *   [31..32] raw_dx      i16, raw PMW3901 counts
 *   [33..34] raw_dy      i16, raw PMW3901 counts
 *   [35]     crc8        poly 0x07, init 0x00, over bytes [2..34]
 *
 * @author PX4 Efire port
 */

#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <errno.h>

#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/module.h>

#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>

#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/sensor_optical_flow.h>

static constexpr uint8_t FRAME_SYNC1 = 0xAA;
static constexpr uint8_t FRAME_SYNC2 = 0x55;
static constexpr uint8_t FRAME_LEN   = 33;
static constexpr unsigned FRAME_SIZE = 36;

class Flowlaser : public px4::ScheduledWorkItem
{
public:
	Flowlaser(const char *port);
	virtual ~Flowlaser();

	virtual int init();

	void print_info();

private:
	char                _port[20] {};
	int                 _fd{-1};

	/* frame assembly */
	uint8_t             _frame[FRAME_SIZE] {};
	unsigned            _frame_index{0};

	hrt_abstime         _last_read{0};

	uORB::PublicationMulti<sensor_optical_flow_s> _sensor_optical_flow_pub{ORB_ID(sensor_optical_flow)};

	perf_counter_t      _sample_perf{perf_alloc(PC_ELAPSED, MODULE_NAME ": read")};
	perf_counter_t      _comms_errors{perf_alloc(PC_COUNT, MODULE_NAME ": com err")};

	uint32_t            _crc_errors{0};

	/* last-frame raw fields for diagnostics */
	int16_t             _last_raw_dx{0};
	int16_t             _last_raw_dy{0};
	uint8_t             _last_valid{0};
	uint8_t             _last_status{0};
	uint32_t            _motion_frames{0};   /* frames where raw != 0 */
	int16_t             _raw_peak{0};        /* max |raw| seen */

	void start();
	void stop();
	void Run() override;
	int  collect();
	void feed(uint8_t c);
	void publish();
};

static uint8_t crc8_atm(const uint8_t *d, uint16_t n)
{
	uint8_t c = 0;

	while (n-- != 0U) {
		c ^= *d++;

		for (uint8_t i = 0; i < 8U; i++) {
			c = (c & 0x80U) ? (uint8_t)((c << 1) ^ 0x07U) : (uint8_t)(c << 1);
		}
	}

	return c;
}

static inline uint32_t get_u32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline uint64_t get_u64(const uint8_t *p)
{
	return (uint64_t)get_u32(p) | ((uint64_t)get_u32(p + 4) << 32);
}

static inline float get_f32(const uint8_t *p)
{
	const uint32_t v = get_u32(p);
	float f;
	memcpy(&f, &v, sizeof(f));
	return f;
}

Flowlaser::Flowlaser(const char *port) :
	ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port))
{
	strncpy(_port, port, sizeof(_port) - 1);
	_port[sizeof(_port) - 1] = '\0';
}

Flowlaser::~Flowlaser()
{
	stop();
	perf_free(_sample_perf);
	perf_free(_comms_errors);
}

int Flowlaser::init()
{
	/* Port is opened lazily in Run() on the persistent work-queue thread:
	 * this task exits after start() returns, and NuttX closes all of its
	 * file descriptors on exit (that killed our RX). The wq thread lives
	 * forever, so the fd must belong to it. */
	if (_port[0] == '\0') {
		PX4_ERR("no port specified");
		return -1;
	}

	start();  /* schedule Run() on the persistent work-queue thread */
	return PX4_OK;
}

void Flowlaser::start()
{
	ScheduleNow();
}

void Flowlaser::stop()
{
	ScheduleClear();

	if (_fd >= 0) {
		::close(_fd);
		_fd = -1;
	}
}

void Flowlaser::feed(uint8_t c)
{
	switch (_frame_index) {
	case 0:
		if (c == FRAME_SYNC1) {
			_frame[_frame_index++] = c;
		}

		break;

	case 1:
		if (c == FRAME_SYNC2) {
			_frame[_frame_index++] = c;

		} else if (c == FRAME_SYNC1) {
			_frame[0] = FRAME_SYNC1;
			_frame_index = 1;

		} else {
			_frame_index = 0;
		}

		break;

	case 2:
		if (c == FRAME_LEN) {
			_frame[_frame_index++] = c;

		} else if (c == FRAME_SYNC1) {
			_frame[0] = FRAME_SYNC1;
			_frame_index = 1;

		} else {
			_frame_index = 0;
		}

		break;

	default:
		_frame[_frame_index++] = c;

		if (_frame_index == FRAME_SIZE) {
			_frame_index = 0;

			/* capture raw diagnostics regardless of CRC */
			_last_raw_dx = (int16_t)(_frame[31] | (_frame[32] << 8));
			_last_raw_dy = (int16_t)(_frame[33] | (_frame[34] << 8));
			_last_valid = _frame[30];
			_last_status = _frame[29];

			if (_last_raw_dx != 0 || _last_raw_dy != 0) {
				_motion_frames++;
				int16_t m = _last_raw_dx < 0 ? -_last_raw_dx : _last_raw_dx;
				int16_t n = _last_raw_dy < 0 ? -_last_raw_dy : _last_raw_dy;
				if (m > _raw_peak) { _raw_peak = m; }
				if (n > _raw_peak) { _raw_peak = n; }
			}

			/* CRC covers bytes [2..34], stored at [35] */
			if (crc8_atm(&_frame[2], FRAME_LEN) == _frame[35]) {
				publish();

			} else {
				_crc_errors++;
				perf_count(_comms_errors);
			}
		}

		break;
	}
}

void Flowlaser::publish()
{
	const uint8_t valid = _frame[30];

	/* rejected by the module's flow driver: no trustworthy motion */
	if (valid == 2U) {
		return;
	}

	const float distance_m = get_f32(&_frame[24]);
	const uint8_t status = _frame[29];

	sensor_optical_flow_s report {};
	report.timestamp_sample = hrt_absolute_time();
	report.timestamp = hrt_absolute_time();
	report.device_id = 0;

	report.pixel_flow[0] = get_f32(&_frame[16]);
	report.pixel_flow[1] = get_f32(&_frame[20]);

	/* no gyro on the module: EKF uses the FC gyro for compensation */
	report.delta_angle_available = false;

	if ((status == 0U) && (distance_m >= 0.01f) && (distance_m < 60.0f)) {
		report.distance_m = distance_m;
		report.distance_available = true;

	} else {
		report.distance_m = -1.0f; /* unknown per PX4 convention */
		report.distance_available = false;
	}

	report.integration_timespan_us = get_u32(&_frame[12]);
	report.quality = _frame[28];
	report.error_count = _crc_errors;

	/* PMW3901MB datasheet-based limits (same as the PX4 pmw3901 driver) */
	report.max_flow_rate = 5.0f;
	report.min_ground_distance = 0.1f;
	report.max_ground_distance = 30.0f;

	_sensor_optical_flow_pub.publish(report);
}

void Flowlaser::Run()
{
	if (_fd < 0) {
		_fd = ::open(_port, O_RDONLY | O_NOCTTY | O_NONBLOCK);

		if (_fd < 0) {
			ScheduleDelayed(1000);
			return;
		}

		/* configure baud etc. on first successful open */
		struct termios uart_config {};
		tcgetattr(_fd, &uart_config);
		uart_config.c_oflag &= ~ONLCR;
		cfsetispeed(&uart_config, B115200);
		cfsetospeed(&uart_config, B115200);
		uart_config.c_cflag |= (CLOCAL | CREAD);
		uart_config.c_cflag &= ~CSIZE;
		uart_config.c_cflag |= CS8;
		uart_config.c_cflag &= ~PARENB;
		uart_config.c_cflag &= ~CSTOPB;
		uart_config.c_cflag &= ~CRTSCTS;
		uart_config.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
		uart_config.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
		uart_config.c_oflag &= ~OPOST;
		uart_config.c_cc[VMIN] = 1;
		uart_config.c_cc[VTIME] = 1;
		tcsetattr(_fd, TCSANOW, &uart_config);
		tcflush(_fd, TCIFLUSH);
	}

	collect();

	/* poll frequently enough to drain the RX FIFO; frames arrive every20 ms */
	ScheduleDelayed(2000);
}

int Flowlaser::collect()
{
	perf_begin(_sample_perf);

	int bytes_available = 0;
	::ioctl(_fd, FIONREAD, (unsigned long)&bytes_available);

	if (bytes_available <= 0) {
		perf_end(_sample_perf);
		return -EAGAIN;
	}

	_last_read = hrt_absolute_time();

	uint8_t buf[64];
	const int to_read = (bytes_available > (int)sizeof(buf)) ? (int)sizeof(buf) : bytes_available;
	const int ret = ::read(_fd, buf, to_read);

	if (ret < 0) {
		if (errno != EAGAIN) {
			perf_count(_comms_errors);
		}

		perf_end(_sample_perf);
		return -EAGAIN;
	}

	for (int i = 0; i < ret; i++) {
		feed(buf[i]);
	}

	perf_end(_sample_perf);
	return OK;
}

void Flowlaser::print_info()
{
	PX4_INFO("Using port '%s'", _port);
	PX4_INFO("CRC errors: %u", (unsigned)_crc_errors);
	PX4_INFO("last frame: raw_dx=%d raw_dy=%d valid=%u status=%u",
		 (int)_last_raw_dx, (int)_last_raw_dy, (unsigned)_last_valid, (unsigned)_last_status);
	PX4_INFO("motion frames seen: %u, raw peak: %d", (unsigned)_motion_frames, (int)_raw_peak);
	perf_print_counter(_sample_perf);
	perf_print_counter(_comms_errors);
}

namespace flowlaser
{

Flowlaser *g_dev;

int start(const char *port);
int stop();
int info();
void usage();

int start(const char *port)
{
	if (g_dev != nullptr) {
		PX4_ERR("already started");
		return 1;
	}

	g_dev = new Flowlaser(port);

	if (g_dev == nullptr) {
		goto fail;
	}

	if (OK != g_dev->init()) {
		goto fail;
	}

	return 0;

fail:

	if (g_dev != nullptr) {
		delete g_dev;
		g_dev = nullptr;
	}

	PX4_ERR("driver start failed");
	return 1;
}

int stop()
{
	if (g_dev != nullptr) {
		PX4_INFO("stopping driver");
		delete g_dev;
		g_dev = nullptr;
		PX4_INFO("driver stopped");

	} else {
		PX4_ERR("driver not running");
		return 1;
	}

	return 0;
}

int info()
{
	if (g_dev == nullptr) {
		PX4_ERR("driver not running");
		return 1;
	}

	g_dev->print_info();
	return 0;
}

void usage()
{
	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description

Serial bus driver for the custom flow_laser optical flow module
(PMW3901MB + VL53L1X over UART at115200 baud).

Setup: set SENS_FLOW_CFG to the serial port, or start explicitly:
flowlaser start -d /dev/ttyS1
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("flowlaser", "driver");
	PRINT_MODULE_USAGE_SUBCATEGORY("optical_flow");
	PRINT_MODULE_USAGE_COMMAND_DESCR("start", "Start driver");
	PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, nullptr, "Serial device", false);
	PRINT_MODULE_USAGE_COMMAND_DESCR("stop", "Stop driver");
	PRINT_MODULE_USAGE_COMMAND_DESCR("info", "Stop driver");
}

} // namespace flowlaser

extern "C" __EXPORT int flowlaser_main(int argc, char *argv[])
{
	int ch;
	const char *device_path = "";
	int myoptind = 1;
	const char *myoptarg = nullptr;

	while ((ch = px4_getopt(argc, argv, "d:", &myoptind, &myoptarg)) != EOF) {
		switch (ch) {
		case 'd':
			device_path = myoptarg;
			break;

		default:
			PX4_WARN("Unknown option!");
			return -1;
		}
	}

	if (myoptind >= argc) {
		goto out_error;
	}

	if (!strcmp(argv[myoptind], "start")) {
		if (strcmp(device_path, "") != 0) {
			return flowlaser::start(device_path);

		} else {
			PX4_WARN("Please specify device path!");
			flowlaser::usage();
			return -1;
		}

	} else if (!strcmp(argv[myoptind], "stop")) {
		return flowlaser::stop();

	} else if (!strcmp(argv[myoptind], "info") || !strcmp(argv[myoptind], "status")) {
		return flowlaser::info();
	}

out_error:
	PX4_ERR("unrecognized command");
	flowlaser::usage();
	return -1;
}
