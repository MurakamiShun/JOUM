#define _GNU_SOURCE

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <limits.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <pty.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define ESC             0x1B
#define CH_UART         0x01
#define CH_JTAG         0x02
#define IO_BUFSZ        4096
#define OUT_BUFSZ       (IO_BUFSZ * 2 + 2)
#define TX_QUEUE_CAP    64
#define MAIN_POLL_USEC  100000

typedef struct {
    int ch;
    size_t len;
    uint8_t data[IO_BUFSZ];
} tx_item_t;

typedef struct {
    tx_item_t items[TX_QUEUE_CAP];
    size_t head;
    size_t tail;
    size_t count;
    bool stopping;
    pthread_mutex_t mutex;
    pthread_cond_t not_empty;
    pthread_cond_t not_full;
} tx_queue_t;

typedef struct {
    int serial_fd;
    size_t jtag_flush_size;
    tx_queue_t *tx_queue;
    int pty_master_fd;
    int *ocd_fd;
    pthread_mutex_t *ocd_mutex;
    atomic_bool *thread_error;
    atomic_bool *ocd_send_error;
} worker_args_t;

static volatile sig_atomic_t g_stop = 0;
static atomic_bool g_shutdown = ATOMIC_VAR_INIT(false);

static bool stopping(void)
{
    return g_stop != 0 || atomic_load_explicit(&g_shutdown, memory_order_relaxed);
}

static void on_signal(int signo)
{
    (void)signo;
    g_stop = 1;
}

static void usage(FILE *fp, const char *prog)
{
    fprintf(fp,
        "Usage: %s SERIAL_DEVICE [options]\n"
        "  SERIAL_DEVICE               Required serial device (e.g. /dev/ttyUSB1)\n"
        "  -b, --baud RATE             Baud rate (default: 115200)\n"
        "  -p, --tcp-port PORT         OpenOCD TCP port (default: 9824)\n"
        "      --rtscts                Enable hardware RTS/CTS flow control\n"
        "      --jtag-flush-size SIZE  JTAG write/drain chunk size (default: 64)\n"
        "  -h, --help                  Show this help\n",
        prog);
}

static int parse_unsigned(const char *s, unsigned long long *value)
{
    char *end = NULL;
    unsigned long long v;

    errno = 0;
    v = strtoull(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || s[0] == '-')
        return -1;
    *value = v;
    return 0;
}

static int baud_to_speed(unsigned baud, speed_t *speed)
{
    switch (baud) {
    case 9600:   *speed = B9600;   return 0;
    case 19200:  *speed = B19200;  return 0;
    case 38400:  *speed = B38400;  return 0;
    case 57600:  *speed = B57600;  return 0;
    case 115200: *speed = B115200; return 0;
#ifdef B230400
    case 230400: *speed = B230400; return 0;
#endif
#ifdef B460800
    case 460800: *speed = B460800; return 0;
#endif
#ifdef B500000
    case 500000: *speed = B500000; return 0;
#endif
#ifdef B576000
    case 576000: *speed = B576000; return 0;
#endif
#ifdef B921600
    case 921600: *speed = B921600; return 0;
#endif
#ifdef B1000000
    case 1000000: *speed = B1000000; return 0;
#endif
#ifdef B1500000
    case 1500000: *speed = B1500000; return 0;
#endif
#ifdef B2000000
    case 2000000: *speed = B2000000; return 0;
#endif
#ifdef B3000000
    case 3000000: *speed = B3000000; return 0;
#endif
#ifdef B4000000
    case 4000000: *speed = B4000000; return 0;
#endif
    default:
        return -1;
    }
}

static int set_nonblocking(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags < 0)
        return -1;
    return fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static int wait_writable(int fd)
{
    struct pollfd pfd = {
        .fd = fd,
        .events = POLLOUT,
        .revents = 0
    };

    for (;;) {
        int ret = poll(&pfd, 1, 100);
        if (ret > 0) {
            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                errno = EIO;
                return -1;
            }
            if (pfd.revents & POLLOUT)
                return 0;
            continue;
        }
        if (ret == 0) {
            if (stopping()) {
                errno = EINTR;
                return -1;
            }
            continue;
        }
        if (errno == EINTR) {
            if (stopping())
                return -1;
            continue;
        }
        return -1;
    }
}

static int write_all_fd(int fd, const uint8_t *buf, size_t len)
{
    size_t off = 0;

    while (off < len) {
        ssize_t n = write(fd, buf + off, len - off);
        if (n > 0) {
            off += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR) {
            if (stopping())
                return -1;
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (wait_writable(fd) == 0)
                continue;
        }
        if (n == 0)
            errno = EIO;
        return -1;
    }
    return 0;
}

static int send_all_socket(int fd, const uint8_t *buf, size_t len)
{
    size_t off = 0;

    while (off < len) {
        ssize_t n = send(fd, buf + off, len - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += (size_t)n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            if (wait_writable(fd) == 0)
                continue;
        }
        if (n == 0)
            errno = EPIPE;
        return -1;
    }
    return 0;
}

static int serial_drain(int fd)
{
    for (;;) {
        if (tcdrain(fd) == 0)
            return 0;
        if (errno == EINTR) {
            if (stopping())
                return -1;
            continue;
        }
        return -1;
    }
}

static int configure_serial(int fd, unsigned baud, bool rtscts)
{
    struct termios tio;
    speed_t speed;

    if (baud_to_speed(baud, &speed) < 0) {
        fprintf(stderr, "Unsupported baud rate: %u\n", baud);
        return -1;
    }
    if (tcgetattr(fd, &tio) < 0) {
        perror("tcgetattr(serial)");
        return -1;
    }

    cfmakeraw(&tio);
    if (cfsetispeed(&tio, speed) < 0 || cfsetospeed(&tio, speed) < 0) {
        perror("cfsetspeed");
        return -1;
    }

    tio.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
    tio.c_cflag |= CS8 | CLOCAL | CREAD;
    tio.c_iflag &= ~(IXON | IXOFF | IXANY);
#ifdef CRTSCTS
    if (rtscts)
        tio.c_cflag |= CRTSCTS;
    else
        tio.c_cflag &= ~CRTSCTS;
#else
    if (rtscts) {
        fprintf(stderr, "RTS/CTS is not supported by this platform\n");
        return -1;
    }
#endif

    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) < 0) {
        perror("tcsetattr(serial)");
        return -1;
    }
    return 0;
}

static int make_raw_tty(int fd)
{
    struct termios tio;
    if (tcgetattr(fd, &tio) < 0)
        return -1;
    cfmakeraw(&tio);
    return tcsetattr(fd, TCSANOW, &tio);
}

static int tx_queue_init(tx_queue_t *q)
{
    memset(q, 0, sizeof(*q));
    if (pthread_mutex_init(&q->mutex, NULL) != 0)
        return -1;
    if (pthread_cond_init(&q->not_empty, NULL) != 0) {
        pthread_mutex_destroy(&q->mutex);
        return -1;
    }
    if (pthread_cond_init(&q->not_full, NULL) != 0) {
        pthread_cond_destroy(&q->not_empty);
        pthread_mutex_destroy(&q->mutex);
        return -1;
    }
    return 0;
}

static void tx_queue_stop(tx_queue_t *q)
{
    pthread_mutex_lock(&q->mutex);
    q->stopping = true;
    pthread_cond_broadcast(&q->not_empty);
    pthread_cond_broadcast(&q->not_full);
    pthread_mutex_unlock(&q->mutex);
}

static void tx_queue_destroy(tx_queue_t *q)
{
    pthread_cond_destroy(&q->not_full);
    pthread_cond_destroy(&q->not_empty);
    pthread_mutex_destroy(&q->mutex);
}

static int tx_queue_push(tx_queue_t *q, int ch,
                         const uint8_t *data, size_t len)
{
    if (len == 0)
        return 0;
    if (len > IO_BUFSZ) {
        errno = EMSGSIZE;
        return -1;
    }

    pthread_mutex_lock(&q->mutex);
    while (q->count == TX_QUEUE_CAP && !q->stopping && !stopping())
        pthread_cond_wait(&q->not_full, &q->mutex);

    if (q->stopping || stopping()) {
        pthread_mutex_unlock(&q->mutex);
        errno = ECANCELED;
        return -1;
    }

    tx_item_t *item = &q->items[q->tail];
    item->ch = ch;
    item->len = len;
    memcpy(item->data, data, len);
    q->tail = (q->tail + 1) % TX_QUEUE_CAP;
    q->count++;
    pthread_cond_signal(&q->not_empty);
    pthread_mutex_unlock(&q->mutex);
    return 0;
}

static int tx_queue_pop(tx_queue_t *q, tx_item_t *item)
{
    pthread_mutex_lock(&q->mutex);
    while (q->count == 0 && !q->stopping && !stopping())
        pthread_cond_wait(&q->not_empty, &q->mutex);

    if (q->stopping || stopping()) {
        pthread_mutex_unlock(&q->mutex);
        return 0;
    }

    *item = q->items[q->head];
    q->head = (q->head + 1) % TX_QUEUE_CAP;
    q->count--;
    pthread_cond_signal(&q->not_full);
    pthread_mutex_unlock(&q->mutex);
    return 1;
}

static int serial_send_item(int serial_fd, int *tx_ch,
                            size_t flush_size, const tx_item_t *item)
{
    uint8_t out[OUT_BUFSZ];
    size_t out_len = 0;

    if (*tx_ch != item->ch) {
        out[out_len++] = ESC;
        out[out_len++] = (uint8_t)item->ch;
        *tx_ch = item->ch;
    }

    if (item->ch == CH_UART) {
        for (size_t i = 0; i < item->len; i++) {
            out[out_len++] = item->data[i];
            if (item->data[i] == ESC)
                out[out_len++] = ESC;
        }
        return write_all_fd(serial_fd, out, out_len);
    }

    if (item->ch != CH_JTAG) {
        errno = EINVAL;
        return -1;
    }

    memcpy(out + out_len, item->data, item->len);
    out_len += item->len;

    for (size_t off = 0; off < out_len; off += flush_size) {
        size_t n = out_len - off;
        if (n > flush_size)
            n = flush_size;
        if (write_all_fd(serial_fd, out + off, n) < 0)
            return -1;
        if (serial_drain(serial_fd) < 0)
            return -1;
    }
    return 0;
}

static void *uart_tx_thread(void *opaque)
{
    worker_args_t *args = opaque;
    int tx_ch = CH_UART;
    tx_item_t item;
    int ret;

    while ((ret = tx_queue_pop(args->tx_queue, &item)) > 0) {
        if (serial_send_item(args->serial_fd, &tx_ch,
                             args->jtag_flush_size, &item) < 0) {
            perror("UART TX thread");
            atomic_store(args->thread_error, true);
            tx_queue_stop(args->tx_queue);
            return NULL;
        }
    }
    return NULL;
}

static void close_ocd_connection_locked(int *ocd_fd)
{
    if (*ocd_fd >= 0) {
        close(*ocd_fd);
        *ocd_fd = -1;
    }
}

static int uart_rx_process(worker_args_t *args, const uint8_t *raw,
                           size_t raw_len, bool *rx_esc)
{
    uint8_t jtag_buf[IO_BUFSZ];
    uint8_t uart_buf[IO_BUFSZ];
    size_t jtag_len = 0;
    size_t uart_len = 0;

    for (size_t i = 0; i < raw_len; i++) {
        uint8_t b = raw[i];
        if (*rx_esc) {
            *rx_esc = false;
            if (b == '0' || b == '1') {
                jtag_buf[jtag_len++] = b;
            } else if (b == ESC) {
                uart_buf[uart_len++] = ESC;
            } else {
                uart_buf[uart_len++] = b;
            }
        } else if (b == ESC) {
            *rx_esc = true;
        } else {
            uart_buf[uart_len++] = b;
        }
    }

    if (jtag_len > 0) {
        pthread_mutex_lock(args->ocd_mutex);
        int fd = *args->ocd_fd;
        if (fd >= 0 && send_all_socket(fd, jtag_buf, jtag_len) < 0) {
            perror("send(OpenOCD) from UART RX thread");
            atomic_store(args->ocd_send_error, true);
        }
        pthread_mutex_unlock(args->ocd_mutex);
    }

    if (uart_len > 0) {
        if (write_all_fd(args->pty_master_fd, uart_buf, uart_len) < 0) {
            if (errno != EIO && errno != EPIPE && errno != EAGAIN && errno != EWOULDBLOCK) {
                perror("write(PTY) from UART RX thread");
                return -1;
            }
        }
    }
    return 0;
}

static void *uart_rx_thread(void *opaque)
{
    worker_args_t *args = opaque;
    bool rx_esc = false;
    uint8_t raw[IO_BUFSZ];

    while (!stopping()) {
        struct pollfd pfd = {
            .fd = args->serial_fd,
            .events = POLLIN,
            .revents = 0
        };
        int pr = poll(&pfd, 1, 100);
        if (pr == 0)
            continue;
        if (pr < 0) {
            if (errno == EINTR) {
                if (stopping())
                    break;
                continue;
            }
            perror("poll(serial RX)");
            atomic_store(args->thread_error, true);
            return NULL;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            fprintf(stderr, "UART RX: serial descriptor poll error (0x%x)\n", pfd.revents);
            atomic_store(args->thread_error, true);
            return NULL;
        }
        if (!(pfd.revents & POLLIN))
            continue;

        for (;;) {
            ssize_t n = read(args->serial_fd, raw, sizeof(raw));
            if (n > 0) {
                if (uart_rx_process(args, raw, (size_t)n, &rx_esc) < 0) {
                    atomic_store(args->thread_error, true);
                    return NULL;
                }
                continue;
            }
            if (n == 0)
                break;
            if (errno == EINTR) {
                if (stopping())
                    return NULL;
                continue;
            }
            if (errno == EAGAIN || errno == EWOULDBLOCK)
                break;
            perror("read(serial RX thread)");
            atomic_store(args->thread_error, true);
            return NULL;
        }
    }
    return NULL;
}

int main(int argc, char **argv)
{
    const char *port = NULL;
    unsigned baud = 115200;
    unsigned tcp_port = 9824;
    size_t jtag_flush_size = 64;
    bool rtscts = false;
    int serial_fd = -1;
    int server_fd = -1;
    int pty_master_fd = -1;
    int pty_slave_fd = -1;
    int ocd_fd = -1;
    char *pty_name;
    tx_queue_t tx_queue;
    pthread_mutex_t ocd_mutex;
    pthread_t tx_thread;
    pthread_t rx_thread;
    bool tx_thread_started = false;
    bool rx_thread_started = false;
    bool tx_queue_initialized = false;
    bool ocd_mutex_initialized = false;
    atomic_bool thread_error = ATOMIC_VAR_INIT(false);
    atomic_bool ocd_send_error = ATOMIC_VAR_INIT(false);
    worker_args_t worker_args;
    int exit_status = EXIT_FAILURE;

    static const struct option long_options[] = {
        {"baud", required_argument, NULL, 'b'},
        {"tcp-port", required_argument, NULL, 'p'},
        {"rtscts", no_argument, NULL, 1001},
        {"jtag-flush-size", required_argument, NULL, 1002},
        {"help", no_argument, NULL, 'h'},
        {NULL, 0, NULL, 0}
    };

    for (;;) {
        int option_index = 0;
        int c = getopt_long(argc, argv, "p:b:h", long_options, &option_index);
        unsigned long long value;
        if (c == -1)
            break;
        switch (c) {
        case 'p':
            if (parse_unsigned(optarg, &value) < 0 || value == 0 || value > 65535) {
                fprintf(stderr, "Invalid TCP port: %s\n", optarg);
                return EXIT_FAILURE;
            }
            tcp_port = (unsigned)value;
            break;
        case 'b':
            if (parse_unsigned(optarg, &value) < 0 || value > UINT_MAX || value == 0) {
                fprintf(stderr, "Invalid baud rate: %s\n", optarg);
                return EXIT_FAILURE;
            }
            baud = (unsigned)value;
            break;
        case 1001:
            rtscts = true;
            break;
        case 1002:
            if (parse_unsigned(optarg, &value) < 0 || value == 0 || value > SIZE_MAX) {
                fprintf(stderr, "Invalid JTAG flush size: %s\n", optarg);
                return EXIT_FAILURE;
            }
            jtag_flush_size = (size_t)value;
            break;
        case 'h':
            usage(stdout, argv[0]);
            return EXIT_SUCCESS;
        default:
            usage(stderr, argv[0]);
            return EXIT_FAILURE;
        }
    }

    if (optind >= argc) {
        fprintf(stderr, "Missing required SERIAL_DEVICE argument.\n");
        usage(stderr, argv[0]);
        return EXIT_FAILURE;
    }
    port = argv[optind++];
    if (optind != argc) {
        fprintf(stderr, "Unexpected extra argument: %s\n", argv[optind]);
        usage(stderr, argv[0]);
        return EXIT_FAILURE;
    }
    if (strcmp(port, "/dev/tty") == 0) {
        fprintf(stderr, "Refusing to use /dev/tty as the physical serial device.\n");
        return EXIT_FAILURE;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;
    sigemptyset(&sa.sa_mask);
    if (sigaction(SIGINT, &sa, NULL) < 0 || sigaction(SIGTERM, &sa, NULL) < 0) {
        perror("sigaction");
        return EXIT_FAILURE;
    }
    signal(SIGPIPE, SIG_IGN);

    serial_fd = open(port, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (serial_fd < 0) {
        perror("open(serial)");
        goto cleanup;
    }
    if (configure_serial(serial_fd, baud, rtscts) < 0)
        goto cleanup;

    server_fd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (server_fd < 0) {
        perror("socket");
        goto cleanup;
    }
    {
        int reuse = 1;
        struct sockaddr_in addr;
        if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse)) < 0) {
            perror("setsockopt(SO_REUSEADDR)");
            goto cleanup;
        }
        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons((uint16_t)tcp_port);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            perror("bind");
            goto cleanup;
        }
        if (listen(server_fd, 1) < 0) {
            perror("listen");
            goto cleanup;
        }
        if (set_nonblocking(server_fd) < 0) {
            perror("fcntl(listener)");
            goto cleanup;
        }
    }

    if (openpty(&pty_master_fd, &pty_slave_fd, NULL, NULL, NULL) < 0) {
        perror("openpty");
        goto cleanup;
    }
    if (make_raw_tty(pty_slave_fd) < 0 || make_raw_tty(pty_master_fd) < 0) {
        perror("tcsetattr(PTY)");
        goto cleanup;
    }
    if (set_nonblocking(pty_master_fd) < 0) {
        perror("fcntl(PTY master)");
        goto cleanup;
    }
    pty_name = ttyname(pty_slave_fd);
    if (pty_name == NULL)
        pty_name = (char *)"(unknown)";

    if (tx_queue_init(&tx_queue) < 0) {
        fprintf(stderr, "Failed to initialize TX queue\n");
        goto cleanup;
    }
    tx_queue_initialized = true;
    if (pthread_mutex_init(&ocd_mutex, NULL) != 0) {
        fprintf(stderr, "Failed to initialize OpenOCD mutex\n");
        goto cleanup;
    }
    ocd_mutex_initialized = true;

    printf("[*] JOUM (JTAG Over UART Multiplexer, pthread version)\n");
    printf("[*] Serial port      : %s @ %u bps (RTS/CTS: %s)\n",
           port, baud, rtscts ? "on" : "off");
    printf("[*] OpenOCD TCP port : 127.0.0.1:%u\n", tcp_port);
    printf("[*] JTAG flush size  : %zu bytes\n", jtag_flush_size);
    printf("[*] TX queue capacity: %u messages\n", TX_QUEUE_CAP);
    printf("[*] Console PTY      : %s  (eg: picocom %s)\n", pty_name, pty_name);
    fflush(stdout);

    /* Initialize the FPGA channel before either worker starts. */
    {
        const uint8_t sync_bytes[2] = {ESC, CH_UART};
        if (write_all_fd(serial_fd, sync_bytes, sizeof(sync_bytes)) < 0) {
            perror("initial serial sync");
            goto cleanup;
        }
    }

    worker_args.serial_fd = serial_fd;
    worker_args.jtag_flush_size = jtag_flush_size;
    worker_args.tx_queue = &tx_queue;
    worker_args.pty_master_fd = pty_master_fd;
    worker_args.ocd_fd = &ocd_fd;
    worker_args.ocd_mutex = &ocd_mutex;
    worker_args.thread_error = &thread_error;
    worker_args.ocd_send_error = &ocd_send_error;

    if (pthread_create(&tx_thread, NULL, uart_tx_thread, &worker_args) != 0) {
        fprintf(stderr, "Failed to create UART TX thread\n");
        goto cleanup;
    }
    tx_thread_started = true;
    if (pthread_create(&rx_thread, NULL, uart_rx_thread, &worker_args) != 0) {
        fprintf(stderr, "Failed to create UART RX thread\n");
        goto cleanup;
    }
    rx_thread_started = true;

    while (!stopping()) {
        fd_set readfds;
        struct timeval timeout = {
            .tv_sec = 0,
            .tv_usec = MAIN_POLL_USEC
        };
        int max_fd = server_fd;
        int monitored_ocd_fd;
        int ret;
        bool accepted_connection = false;

        if (atomic_load(&thread_error)) {
            fprintf(stderr, "A UART worker thread failed.\n");
            goto cleanup;
        }

        if (atomic_exchange(&ocd_send_error, false)) {
            pthread_mutex_lock(&ocd_mutex);
            close_ocd_connection_locked(&ocd_fd);
            pthread_mutex_unlock(&ocd_mutex);
        }

        pthread_mutex_lock(&ocd_mutex);
        monitored_ocd_fd = ocd_fd;
        pthread_mutex_unlock(&ocd_mutex);

        FD_ZERO(&readfds);
        FD_SET(server_fd, &readfds);
        FD_SET(pty_master_fd, &readfds);
        if (pty_master_fd > max_fd)
            max_fd = pty_master_fd;
        if (monitored_ocd_fd >= 0) {
            if (monitored_ocd_fd >= FD_SETSIZE) {
                fprintf(stderr, "OpenOCD socket fd exceeds FD_SETSIZE\n");
                goto cleanup;
            }
            FD_SET(monitored_ocd_fd, &readfds);
            if (monitored_ocd_fd > max_fd)
                max_fd = monitored_ocd_fd;
        }
        if (max_fd >= FD_SETSIZE) {
            fprintf(stderr, "File descriptor exceeds FD_SETSIZE\n");
            goto cleanup;
        }

        ret = select(max_fd + 1, &readfds, NULL, NULL, &timeout);
        if (ret < 0) {
            if (errno == EINTR) {
                if (stopping())
                    break;
                continue;
            }
            perror("select");
            goto cleanup;
        }

        /* A. Accept a new OpenOCD connection. */
        if (FD_ISSET(server_fd, &readfds)) {
            struct sockaddr_in peer;
            socklen_t peer_len = sizeof(peer);
            int new_fd = accept(server_fd, (struct sockaddr *)&peer, &peer_len);
            if (new_fd >= 0) {
                int one = 1;
                if (set_nonblocking(new_fd) < 0) {
                    perror("fcntl(OpenOCD socket)");
                    close(new_fd);
                } else {
                    (void)setsockopt(new_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
                    pthread_mutex_lock(&ocd_mutex);
                    close_ocd_connection_locked(&ocd_fd);
                    ocd_fd = new_fd;
                    atomic_store(&ocd_send_error, false);
                    pthread_mutex_unlock(&ocd_mutex);
                    accepted_connection = true;
                    printf("[+] OpenOCD connected\n");
                    fflush(stdout);
                }
            } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                perror("accept");
            }
        }

        /* B. OpenOCD -> FPGA: enqueue only; UART TX runs independently. */
        if (!accepted_connection && monitored_ocd_fd >= 0 &&
            FD_ISSET(monitored_ocd_fd, &readfds)) {
            uint8_t data[IO_BUFSZ];
            pthread_mutex_lock(&ocd_mutex);
            if (ocd_fd == monitored_ocd_fd) {
                ssize_t n = recv(ocd_fd, data, sizeof(data), 0);
                if (n == 0) {
                    printf("[-] OpenOCD disconnected\n");
                    fflush(stdout);
                    close_ocd_connection_locked(&ocd_fd);
                } else if (n > 0) {
                    pthread_mutex_unlock(&ocd_mutex);
                    if (tx_queue_push(&tx_queue, CH_JTAG, data, (size_t)n) < 0 && !g_stop) {
                        perror("enqueue JTAG");
                        goto cleanup;
                    }
                    goto after_ocd_read;
                } else if (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
                    perror("recv(OpenOCD)");
                    close_ocd_connection_locked(&ocd_fd);
                }
            }
            pthread_mutex_unlock(&ocd_mutex);
        }
        after_ocd_read:

        /* C. Console PTY -> FPGA: enqueue UART data. */
        if (FD_ISSET(pty_master_fd, &readfds)) {
            uint8_t data[IO_BUFSZ];
            ssize_t n = read(pty_master_fd, data, sizeof(data));
            if (n > 0) {
                if (tx_queue_push(&tx_queue, CH_UART, data, (size_t)n) < 0 && !g_stop) {
                    perror("enqueue UART console data");
                    goto cleanup;
                }
            } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK &&
                       errno != EINTR && errno != EIO) {
                perror("read(PTY master)");
            }
        }
    }

    exit_status = EXIT_SUCCESS;

cleanup:
    g_stop = 1;
    atomic_store_explicit(&g_shutdown, true, memory_order_relaxed);
    if (tx_queue_initialized)
        tx_queue_stop(&tx_queue);
    if (tx_thread_started)
        pthread_join(tx_thread, NULL);
    if (rx_thread_started)
        pthread_join(rx_thread, NULL);

    if (ocd_mutex_initialized) {
        pthread_mutex_lock(&ocd_mutex);
        close_ocd_connection_locked(&ocd_fd);
        pthread_mutex_unlock(&ocd_mutex);
        pthread_mutex_destroy(&ocd_mutex);
    } else if (ocd_fd >= 0) {
        close(ocd_fd);
    }

    if (server_fd >= 0)
        close(server_fd);
    if (pty_master_fd >= 0)
        close(pty_master_fd);
    if (pty_slave_fd >= 0)
        close(pty_slave_fd);
    if (serial_fd >= 0)
        close(serial_fd);
    if (tx_queue_initialized)
        tx_queue_destroy(&tx_queue);

    if (g_stop && exit_status == EXIT_SUCCESS) {
        printf("\n[*] Shutting down JOUM...\n");
        fflush(stdout);
    }
    return exit_status;
}
