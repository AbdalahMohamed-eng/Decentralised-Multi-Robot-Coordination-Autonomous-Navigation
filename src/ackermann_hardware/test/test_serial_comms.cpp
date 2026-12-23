// SerialComms against a pseudo terminal in place of the motor controller: no robot needed.
// It shows the behaviour of this class only, not that the real motor controller stops the wheels.
#include <fcntl.h>
#include <gtest/gtest.h>
#include <pty.h>
#include <unistd.h>

#include <cstring>
#include <string>

#include "ackermann_hardware/serial_comms.hpp"

class SerialTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    char name[128];
    ASSERT_EQ(openpty(&mcu_, &slave_, name, nullptr, nullptr), 0);
    port_ = name;
    ASSERT_TRUE(comms_.connect(port_, 115200, 1000)) << comms_.last_error();
    close(slave_);
  }
  void TearDown() override
  {
    if (mcu_ >= 0) {close(mcu_);}
  }
  void send(int32_t left, bool corrupt = false)
  {
    FirmwareData d{};
    d.header1 = 0xAA; d.header2 = 0x55; d.leftTicks = left; d.rightTicks = -left; d.gyroZ = 0.5f;
    auto * p = reinterpret_cast<uint8_t *>(&d);
    for (size_t k = 0; k < sizeof(d) - 1; ++k) {d.checksum += p[k];}
    if (corrupt) {d.checksum += 1;}
    ASSERT_EQ(write(mcu_, &d, sizeof(d)), static_cast<ssize_t>(sizeof(d)));
    usleep(20000);
  }
  bool read_packet()
  {
    return comms_.read_sensor_values(left_, right_, imu_, reset_, io_ok_);
  }
  int mcu_ = -1, slave_ = -1, left_ = 0, right_ = 0;
  double imu_[6] = {};
  bool reset_ = false, io_ok_ = false;
  std::string port_;
  SerialComms comms_;
};

TEST_F(SerialTest, reads_the_newest_valid_packet)
{
  EXPECT_FALSE(read_packet());
  EXPECT_TRUE(io_ok_);
  send(10);
  send(20);
  ASSERT_TRUE(read_packet());
  EXPECT_EQ(left_, 20);
  EXPECT_EQ(right_, -20);
  EXPECT_NEAR(imu_[5], 0.5, 1e-6);
}

TEST_F(SerialTest, corrupt_packet_is_not_used)
{
  send(30, true);
  EXPECT_FALSE(read_packet());
  EXPECT_TRUE(io_ok_);
}

TEST_F(SerialTest, writes_the_wheel_speeds)
{
  ASSERT_TRUE(comms_.set_motor_values(0.0f, 0.0f));
  usleep(20000);
  char buf[32] = {};
  ASSERT_GT(read(mcu_, buf, sizeof(buf) - 1), 0);
  EXPECT_STREQ(buf, "0 0\n");
}

TEST_F(SerialTest, unplugged_port_is_reported_and_does_not_throw)
{
  close(mcu_);
  mcu_ = -1;
  bool failed = false;
  EXPECT_NO_THROW({
    for (int k = 0; k < 20 && !failed; ++k) {
      failed = !comms_.set_motor_values(1.0f, 1.0f);
      read_packet();
      failed = failed || !io_ok_;
      usleep(5000);
    }
  });
  EXPECT_TRUE(failed);
  EXPECT_FALSE(comms_.last_error().empty());
}

TEST(SerialNoDevice, missing_device_is_an_error_not_a_crash)
{
  SerialComms c;
  bool ok = true;
  EXPECT_NO_THROW(ok = c.connect("/dev/does_not_exist", 115200, 1000));
  EXPECT_FALSE(ok);
  EXPECT_NO_THROW(ok = c.set_motor_values(0.0f, 0.0f));
  EXPECT_FALSE(ok);
}
