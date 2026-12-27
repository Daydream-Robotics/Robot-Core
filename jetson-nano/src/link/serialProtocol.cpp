/** Nano-side serial transport. */
#include "protocol/serialProtocol.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include "config/constants/nanoConstants.hpp"

/**
 * @brief writes a short string to a sysfs file
 *
 * @param path file to write, e.g. "/sys/class/gpio/export"
 * @param text text to write
 * @return bool false if the file couldn't be opened or the write failed
 */
static bool writeFile(const std::string& path, const std::string& text) {
    // open for writing only
    int file = open(path.c_str(), O_WRONLY);
    // file doesn't exist or no permission
    if (file < 0) {
        return false;
    }

    // write out
    ssize_t written = write(file, text.data(), text.size());

    close(file);
    return written == static_cast<ssize_t>(text.size());
}

SerialProtocol::~SerialProtocol() {
    // close the DE pin value file if it was opened
    if (m_deFd >= 0) {
        close(m_deFd);
    }

    // close the UART if it was opened
    if (m_fd >= 0) {
        close(m_fd);
    }
}

int SerialProtocol::openPort(const std::string& path) {
    // open serial device (read/write, no controlling terminal)
    int fd = open(path.c_str(), O_RDWR | O_NOCTTY);
    // if failed to open port return -1
    if (fd < 0) {
        return -1;
    }

    struct termios tty;
    // retrieve current terminal attributes
    if (tcgetattr(fd, &tty) != 0) {
        close(fd);
        return -1;
    }

    // set input/output baud rate
    cfsetospeed(&tty, m_baud);
    cfsetispeed(&tty, m_baud);

    // configure 8 data bits, enable receiver, ignore modem control lines
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8 | CLOCAL | CREAD;
    // no parity, 1 stop bit, no hardware flow control
    tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
    // disable software flow control and special handling of input bytes
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    // disable canonical mode, echo, signals, and extended input processing
    tty.c_lflag &= ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    // disable output processing (raw output mode)
    tty.c_oflag &= ~OPOST;
    // read behavior: return what's there, or wait at most 0.1s if nothing is
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 1;

    // apply configuration immediately
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        close(fd);
        return -1;
    }

    // throw away anything received before now
    tcflush(fd, TCIOFLUSH);
    return fd;
}

void SerialProtocol::closePort() {
    std::lock_guard<std::mutex> lock(m_fdMutex);

    if (m_fd >= 0) {
        close(m_fd);
        m_fd = -1;
    }

    // drop the partial frame from the lost port
    m_rxBufferPos = 0;
    m_inFrame = false;
    m_nextOpenTry = std::chrono::steady_clock::now() + std::chrono::milliseconds(NANO_LINK_REOPEN_MS);

    std::fprintf(stderr, "[LINK] lost %s, reopening every %d ms\n", m_port.c_str(), NANO_LINK_REOPEN_MS);
}

void SerialProtocol::reopenPort() {
    // set the earliest time for the next try
    m_nextOpenTry = std::chrono::steady_clock::now() + std::chrono::milliseconds(NANO_LINK_REOPEN_MS);

    // try the path the port was first opened with
    std::string path = m_port;
    int fd = openPort(path);

    // if the set path doesn't open look for the brain's user port by name
    if (fd < 0) {
        // folder where Linux lists serial devices by name
        const std::string dir = "/dev/serial/by-id/";
        
        if (DIR* list = opendir(dir.c_str())) {
            // go through every device in the folder
            while (dirent* entry = readdir(list)) {
                const std::string name = entry->d_name;
                // ending of the brain's user port name
                const std::string suffix = "-if02";
                // if the name contains NANO_LINK_BY_ID_MATCH and ends in the suffix open it and stop looking
                if (name.find(NANO_LINK_BY_ID_MATCH) != std::string::npos && name.size() > suffix.size() &&
                    name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
                    path = dir + name;
                    fd = openPort(path);
                    break;
                }
            }
            closedir(list);
        }
    }

    // if neither path opened return, readBytes() tries again later
    if (fd < 0) {
        return;
    }

    // lock out the writer and store the new port
    std::lock_guard<std::mutex> lock(m_fdMutex);
    m_fd = fd;
    std::fprintf(stderr, "[LINK] reopened the brain link on %s\n", path.c_str());
}

bool SerialProtocol::setUpMicrocontrollerSerial(const char* port, speed_t baud, int deGpio) {
    m_port = port;
    m_baud = baud;

    m_fd = openPort(m_port);
    // failed to open port
    if (m_fd < 0) {
        return false;
    }

    // transceiver direction pin through sysfs
    if (deGpio >= 0) {
        std::string gpio = std::to_string(deGpio);
        std::string dir = "/sys/class/gpio/gpio" + gpio;

        // fails harmlessly if already exported
        writeFile("/sys/class/gpio/export", gpio);

        // make it an output, starting low = receive. right after export udev may not have set
        // the permissions on direction yet, so retry every 10 ms for up to 1 s
        bool isOutput = false;
        for (int attempt = 0; attempt < 100 && !isOutput; attempt++) {
            isOutput = writeFile(dir + "/direction", "low");
            if (!isOutput) {
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }

        // still not an output, so DE can't be driven
        if (!isOutput) {
            return false;
        }

        // keep the value file open so setDE() is a single write
        m_deFd = open((dir + "/value").c_str(), O_WRONLY);

        // GPIO missing or no permission
        if (m_deFd < 0) {
            return false;
        }
    }
    return true;
}

bool SerialProtocol::isValidPacketType(uint16_t type) {
    // the nano only receives what the brain sends
    return type == packets::STATE || type == packets::LOG;
}

int SerialProtocol::readBytes() {
    // free space left in m_rxBuffer
    size_t space = m_rxBuffer.size() - m_rxBufferPos;
    // if no room return
    if (space == 0) {
        return 0;
    }

    // if the port was lost try to reopen it every NANO_LINK_REOPEN_MS and wait 0.1 s between checks
    if (m_fd < 0) {
        if (!m_port.empty() && std::chrono::steady_clock::now() >= m_nextOpenTry) {
            reopenPort();
        }

        if (m_fd < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            return 0;
        }
    }

    // wait up to 0.1 s for bytes or a hangup
    pollfd ready{m_fd, POLLIN, 0};
    int events = poll(&ready, 1, 100);
    // timed out with nothing, or interrupted
    if (events <= 0) {
        return 0;
    }

    // if the device went away close the port so it can be reopened
    if (ready.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        closePort();
        return 0;
    }

    // append to the end of the buffered data
    ssize_t n = read(m_fd, m_rxBuffer.data() + m_rxBufferPos, space);
    // if interrupted try again on the next call
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) {
        return 0;
    }
    // if the read failed or found nothing after poll said there was data the device went away
    if (n <= 0) {
        closePort();
        return 0;
    }

    // count the new bytes as buffered
    m_rxBufferPos += n;
    return static_cast<int>(n);
}

bool SerialProtocol::writeBytes(const uint8_t* data, size_t n) {
    // keep the reader from closing or reopening the port mid-frame
    std::lock_guard<std::mutex> lock(m_fdMutex);

    // port not opened yet, or lost
    if (m_fd < 0) {
        return false;
    }

    // take the bus
    setDE(true);

    // keep writing until every byte is handed to the UART
    while (n > 0) {
        // write the rest of the frame to the UART
        ssize_t written = write(m_fd, data, n);
        // write failed, release the bus before giving up
        if (written <= 0) {
            setDE(false);
            return false;
        }

        // move past what was written
        data += written;
        n -= written;
    }

    // wait for the UART to finish sending
    tcdrain(m_fd);

    // hold the bus ~2 byte times before releasing it
    auto until = std::chrono::steady_clock::now() + std::chrono::microseconds(25);
    // busy-wait
    while (std::chrono::steady_clock::now() < until) {}

    // release the bus so the brain can talk
    setDE(false);
    return true;
}

void SerialProtocol::setDE(bool on) {
    // no DE pin with an auto-direction transceiver
    if (m_deFd >= 0) {
        // sysfs value: "1" = high = transmit, "0" = low = receive. pwrite at offset 0 so the file never needs a seek
        (void)pwrite(m_deFd, on ? "1" : "0", 1, 0);
    }
}
