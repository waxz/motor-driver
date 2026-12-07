#ifndef SERIAL_PORT_H
#define SERIAL_PORT_H

#include <termios.h>
#include <sys/select.h>
#include <string>
#include <string.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <linux/serial.h>
#include <unistd.h>
#include <iostream>
#include <memory>
#include <chrono>
#include <queue>
#include <array>
void print_data(const uint8_t* data, uint8_t len)
{
  for (int i = 0; i < len; i++)
  {
    printf("%02x ", data[i]);
  }
  printf("\n");
}

class SerialPort
{
public:
  using SharedPtr = std::shared_ptr<SerialPort>;

  SerialPort(std::string port, speed_t baudrate, int timeout_ms = 2)
  {
    set_timeout(timeout_ms);
    Init(port, baudrate);
  }

  ~SerialPort()
  {
    close(fd_);
  }

  ssize_t send(const uint8_t* data, size_t len)
  {
    // tcflush(fd_, TCIFLUSH);
    ssize_t ret = ::write(fd_, data, len);
    // tcdrain(fd_);
    return ret;
  }

  // Waits up to the timeout for data, then reads what is there (at most len bytes)
  ssize_t recv(uint8_t* data, size_t len)
  {
    return recv_within(data, len, timeout_);
  }

  // One frame of `len` bytes starting with `head`, waiting up to the timeout for all of it.
  // Leaves `data` unchanged if no whole frame came in time (the bytes stay queued).
  void recv(uint8_t* data, uint8_t head, ssize_t len)
  {
    using clock = std::chrono::steady_clock;
    const clock::time_point deadline =
        clock::now() + std::chrono::seconds(timeout_.tv_sec) + std::chrono::microseconds(timeout_.tv_usec);
    while (true)
    {
      // Find the frame header
      while (recv_queue.size() >= static_cast<size_t>(len) && recv_queue.front() != head)
      {
        recv_queue.pop();
      }
      if (recv_queue.size() >= static_cast<size_t>(len))
      {
        for (ssize_t i = 0; i < len; i++)
        {
          data[i] = recv_queue.front();
          recv_queue.pop();
        }
        return;
      }
      const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - clock::now()).count();
      if (left <= 0)
      {
        return;
      }
      timeval wait{static_cast<time_t>(left / 1000000), static_cast<suseconds_t>(left % 1000000)};
      const ssize_t recv_len = recv_within(recv_buf.data(), recv_buf.size(), wait);
      if (recv_len < 0)
      {
        return;
      }
      for (ssize_t i = 0; i < recv_len; i++)
      {
        recv_queue.push(recv_buf[i]);
      }
    }
  }

  void set_timeout(int timeout_ms)
  {
    timeout_.tv_sec = timeout_ms / 1000;
    timeout_.tv_usec = (timeout_ms % 1000) * 1000;
  }

private:
  // select() on Linux writes the time left back into its timeout, so it always gets a copy: passing
  // timeout_ itself shrank it on every wait until reads stopped waiting at all, and a reply that
  // came a little late was read by the next call (every feedback one exchange old)
  ssize_t recv_within(uint8_t* data, size_t len, timeval timeout)
  {
    FD_ZERO(&rSet_);
    FD_SET(fd_, &rSet_);
    switch (select(fd_ + 1, &rSet_, NULL, NULL, &timeout))
    {
    case -1: // error
      return -1;
    case 0: // timeout
      return 0;
    default:
      return ::read(fd_, data, len);
    }
  }

  void Init(std::string port, speed_t baudrate)
  {
    int ret;
    // Open serial port
    fd_ = open(port.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0)
    {
      printf("Open serial port %s failed\n", port.c_str());
      exit(-1);
    }

    // Set attributes
    struct termios option;
    memset(&option, 0, sizeof(option));
    ret = tcgetattr(fd_, &option);

    option.c_oflag = 0;
    option.c_lflag = 0;
    option.c_iflag = 0;

    cfsetispeed(&option, baudrate);
    cfsetospeed(&option, baudrate);

    option.c_cflag &= ~CSIZE;
    option.c_cflag |= CS8; // 8
    option.c_cflag &= ~PARENB; // no parity
    option.c_iflag &= ~INPCK; // no parity
    option.c_cflag &= ~CSTOPB; // 1 stop bit

    option.c_cc[VTIME] = 0;
    option.c_cc[VMIN] = 0;
    option.c_lflag |= CBAUDEX;

    ret = tcflush(fd_, TCIFLUSH);
    ret = tcsetattr(fd_, TCSANOW, &option);
  }

  int fd_;
	fd_set rSet_;
  timeval timeout_;

  std::queue<uint8_t> recv_queue;
  std::array<uint8_t, 1024> recv_buf;
};

#endif // SERIAL_PORT_H