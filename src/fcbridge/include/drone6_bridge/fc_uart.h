#pragma once
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

#include <stdint.h>
#include <string.h>

#define PI_UART "/dev/ttyAS4"

class FC_UART {
private:
  int serial_port = -1;

public:
  bool works;
  FC_UART(const FC_UART &) = delete;
  FC_UART &operator=(const FC_UART &) = delete;
  FC_UART(const char *port = PI_UART) {

    // Crazy linux uart setup from
    // https://medium.com/geekculture/raspberry-pi-c-libraries-for-working-with-i2c-spi-and-uart-4677f401b584
    serial_port = open(port, O_RDWR);
    if (serial_port == -1) {
      printf("Error %i from open: %s\n", errno, strerror(errno));
      works = false;
      return;
    }
    struct termios tty;
    if (tcgetattr(serial_port, &tty) != 0) {
      printf("Error %i from tcgetattr: %s\n", errno, strerror(errno));
      works = false;
      return;
    }
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= CREAD | CLOCAL;
    tty.c_lflag &= ~ICANON;
    tty.c_lflag &= ~ECHO;
    tty.c_lflag &= ~ECHOE;
    tty.c_lflag &= ~ECHONL;
    tty.c_lflag &= ~ISIG;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;
    tty.c_oflag &= ~ONLCR;
    tty.c_cc[VTIME] = 0;
    tty.c_cc[VMIN] = 0;
    cfsetispeed(&tty, B500000);
    cfsetospeed(&tty, B500000);
    if (tcsetattr(serial_port, TCSANOW, &tty) != 0) {
      printf("Error %i from tcsetattr: %s\n", errno, strerror(errno));
      works = false;
    } else {
      works = true;
    }
  };

  ~FC_UART() {
    if (serial_port != -1) {
      close(serial_port);
    }
  }

  /// file descriptor of the port, for poll()
  int fd() const { return serial_port; }

  bool read_byte(uint8_t &out) {
    int num_bytes = read(serial_port, &out, 1);
    if (num_bytes < 0) {
      printf("Error reading: %s", strerror(errno));
      return false;
    }
    if (num_bytes == 0) {
      return false;
    }
    return true;
  };

  // Reads up to len bytes without blocking and returns num bytes read
  int read_bytes(uint8_t *buf, size_t len) {
    int num_bytes = read(serial_port, buf, len);
    if (num_bytes < 0) {
      printf("Error reading: %s", strerror(errno));
      return 0;
    }
    return num_bytes;
  };

  // Writes len bytes, returns false if not all of them were accepted
  bool write_bytes(const uint8_t *buf, size_t len) {
    ssize_t num_bytes = write(serial_port, buf, len);
    if (num_bytes < 0) {
      printf("Error writing: %s\n", strerror(errno));
      return false;
    }
    return static_cast<size_t>(num_bytes) == len;
  };
};
