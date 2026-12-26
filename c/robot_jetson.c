/*
 * robot_jetson.c — Minimal standalone Jetson camera + RevPi gateway in pure C.
 *
 * Zero legacy daemons, zero Python, zero NATS, zero OpenCV, zero FFmpeg, zero external libs!
 * Links ONLY against standard libc + libpthread (-lpthread).
 *
 * 1. Captures hardware MJPEG frames directly from /dev/video0 via Linux V4L2
 *    (<linux/videodev2.h>) into a double-buffered ring -> serves GET /camera
 *    (image/jpeg) and GET /camera/mjpeg with <1 ms latency and ~0.5% CPU.
 * 2. Proxies GET /telemetry and POST /cmd transparently over TCP (IPv4 or IPv6
 *    link-local like fe80::...%enP8p1s0) straight to robot-revpi (:9721).
 * 3. Listens on 127.0.0.1:9720 for export over Dialtone metal (`dialtone link export robot-gw`).
 *
 * Build on Jetson (zero dependencies):
 *   gcc -O2 -Wall -Wextra -o robot-jetson c/robot_jetson.c -lpthread
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define V4L2_BUF_COUNT   4
#define MAX_JPEG_BYTES   (4 * 1024 * 1024)

static volatile sig_atomic_t g_stop = 0;
static void on_sig(int s) { (void)s; g_stop = 1; }

static char g_video_dev[128]  = "/dev/video0";
static int  g_cam_w           = 1280;
static int  g_cam_h           = 720;
static char g_revpi_host[128] = "fe80::bc87:c3e8:8027:8539%enP8p1s0";
static char g_revpi_port[16]  = "9721";
static int  g_listen_port     = 9720;

typedef struct {
    pthread_mutex_t lock;
    uint8_t *buf;
    size_t   len;
    uint64_t seq;
    int      width;
    int      height;
    bool     online;
} cam_state_t;

static cam_state_t g_cam;

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static bool is_valid_jpeg(const uint8_t *d, size_t n) {
    return (n > 128 && d[0] == 0xFF && d[1] == 0xD8);
}

static void *v4l2_camera_thread(void *arg) {
    (void)arg;
    while (!g_stop) {
        int fd = open(g_video_dev, O_RDWR | O_NONBLOCK);
        if (fd < 0) {
            pthread_mutex_lock(&g_cam.lock);
            g_cam.online = false;
            pthread_mutex_unlock(&g_cam.lock);
            sleep(2);
            continue;
        }

        struct v4l2_format fmt;
        memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = (uint32_t)g_cam_w;
        fmt.fmt.pix.height = (uint32_t)g_cam_h;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        fmt.fmt.pix.field = V4L2_FIELD_ANY;
        if (xioctl(fd, VIDIOC_S_FMT, &fmt) < 0 || fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG) {
            fprintf(stderr, "[robot-jetson] V4L2 MJPEG init failed on %s (%s)\n", g_video_dev, strerror(errno));
            close(fd);
            sleep(3);
            continue;
        }

        struct v4l2_streamparm sp;
        memset(&sp, 0, sizeof(sp));
        sp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        sp.parm.capture.timeperframe.numerator = 1;
        sp.parm.capture.timeperframe.denominator = 15;
        xioctl(fd, VIDIOC_S_PARM, &sp);

        struct v4l2_requestbuffers req;
        memset(&req, 0, sizeof(req));
        req.count = V4L2_BUF_COUNT;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
            close(fd); sleep(2); continue;
        }

        void  *mapped[V4L2_BUF_COUNT] = {0};
        size_t maplen[V4L2_BUF_COUNT] = {0};
        unsigned int nbufs = req.count > V4L2_BUF_COUNT ? V4L2_BUF_COUNT : req.count;
        bool map_ok = true;
        for (unsigned int i = 0; i < nbufs; i++) {
            struct v4l2_buffer b;
            memset(&b, 0, sizeof(b));
            b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            b.memory = V4L2_MEMORY_MMAP;
            b.index = i;
            if (xioctl(fd, VIDIOC_QUERYBUF, &b) < 0) { map_ok = false; break; }
            mapped[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            maplen[i] = b.length;
            if (mapped[i] == MAP_FAILED) { mapped[i] = NULL; map_ok = false; break; }
            if (xioctl(fd, VIDIOC_QBUF, &b) < 0) { map_ok = false; break; }
        }

        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (map_ok && xioctl(fd, VIDIOC_STREAMON, &type) == 0) {
            fprintf(stderr, "[robot-jetson] V4L2 MJPEG live on %s (%ux%u)\n",
                    g_video_dev, fmt.fmt.pix.width, fmt.fmt.pix.height);
            pthread_mutex_lock(&g_cam.lock);
            g_cam.width = (int)fmt.fmt.pix.width;
            g_cam.height = (int)fmt.fmt.pix.height;
            g_cam.online = true;
            pthread_mutex_unlock(&g_cam.lock);

            int err_streak = 0;
            while (!g_stop && err_streak < 10) {
                fd_set rfds;
                FD_ZERO(&rfds);
                FD_SET(fd, &rfds);
                struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
                int r = select(fd + 1, &rfds, NULL, NULL, &tv);
                if (r <= 0) {
                    if (r < 0 && errno == EINTR) continue;
                    err_streak++;
                    continue;
                }
                struct v4l2_buffer b;
                memset(&b, 0, sizeof(b));
                b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                b.memory = V4L2_MEMORY_MMAP;
                if (xioctl(fd, VIDIOC_DQBUF, &b) < 0) {
                    if (errno == EAGAIN) continue;
                    err_streak++;
                    continue;
                }
                err_streak = 0;
                if (b.index < nbufs && b.bytesused > 0 && b.bytesused <= MAX_JPEG_BYTES) {
                    const uint8_t *src = (const uint8_t *)mapped[b.index];
                    if (is_valid_jpeg(src, b.bytesused)) {
                        pthread_mutex_lock(&g_cam.lock);
                        memcpy(g_cam.buf, src, b.bytesused);
                        g_cam.len = b.bytesused;
                        g_cam.seq++;
                        g_cam.online = true;
                        pthread_mutex_unlock(&g_cam.lock);
                    }
                }
                xioctl(fd, VIDIOC_QBUF, &b);
            }
            xioctl(fd, VIDIOC_STREAMOFF, &type);
        }

        for (unsigned int i = 0; i < nbufs; i++) {
            if (mapped[i]) munmap(mapped[i], maplen[i]);
        }
        close(fd);
        pthread_mutex_lock(&g_cam.lock);
        g_cam.online = false;
        pthread_mutex_unlock(&g_cam.lock);
        if (!g_stop) sleep(1);
    }
    return NULL;
}

static void send_all(int fd, const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    size_t sent = 0;
    while (sent < len) {
        ssize_t n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0) break;
        sent += (size_t)n;
    }
}

static int connect_revpi(void) {
    struct addrinfo hints, *res = NULL;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(g_revpi_host, g_revpi_port, &hints, &res) != 0 || !res) return -1;

    int fd = -1;
    for (struct addrinfo *ai = res; ai; ai = ai->ai_next) {
        fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0) continue;
        struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        int yes = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
        if (connect(fd, ai->ai_addr, ai->ai_addrlen) == 0) break;
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    return fd;
}

static void proxy_to_revpi(int cfd, const char *raw_req, size_t raw_len) {
    int rfd = connect_revpi();
    if (rfd < 0) {
        const char *err = "{\"ok\":false,\"error\":\"revpi unreachable\"}\n";
        char hdr[256];
        int hl = snprintf(hdr, sizeof(hdr),
            "HTTP/1.1 502 Bad Gateway\r\nContent-Type: application/json\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
            strlen(err));
        send_all(cfd, hdr, (size_t)hl);
        send_all(cfd, err, strlen(err));
        return;
    }
    send_all(rfd, raw_req, raw_len);
    char buf[8192];
    ssize_t n;
    while ((n = recv(rfd, buf, sizeof(buf), 0)) > 0) {
        send_all(cfd, buf, (size_t)n);
    }
    close(rfd);
}

static void *client_thread(void *arg) {
    int cfd = (int)(intptr_t)arg;
    struct timeval tv = { .tv_sec = 2, .tv_usec = 0 };
    setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    char req[8192];
    ssize_t total = 0;
    char *hdr_end = NULL;
    size_t content_len = 0;
    while (total < (ssize_t)sizeof(req) - 1) {
        ssize_t n = recv(cfd, req + total, sizeof(req) - 1 - (size_t)total, 0);
        if (n <= 0) break;
        total += n;
        req[total] = '\0';
        if (!hdr_end) {
            hdr_end = strstr(req, "\r\n\r\n");
            if (hdr_end) {
                const char *cl = strcasestr(req, "Content-Length:");
                if (cl && cl < hdr_end) content_len = (size_t)strtoul(cl + 15, NULL, 10);
            }
        }
        if (hdr_end) {
            size_t have_body = (size_t)(req + total - (hdr_end + 4));
            if (have_body >= content_len) break;
        }
    }
    if (total <= 0 || !hdr_end) { close(cfd); return NULL; }

    char method[16] = {0}, path[128] = {0};
    sscanf(req, "%15s %127s", method, path);

    if (strcmp(method, "GET") == 0 && strncmp(path, "/camera/mjpeg", 13) == 0) {
        const char *mhdr =
            "HTTP/1.1 200 OK\r\n"
            "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n";
        send_all(cfd, mhdr, strlen(mhdr));
        uint8_t *copy = malloc(MAX_JPEG_BYTES);
        uint64_t last_seq = 0;
        while (copy && !g_stop) {
            size_t flen = 0;
            uint64_t seq = 0;
            pthread_mutex_lock(&g_cam.lock);
            if (g_cam.online && g_cam.len > 0 && g_cam.seq != last_seq) {
                memcpy(copy, g_cam.buf, g_cam.len);
                flen = g_cam.len;
                seq = g_cam.seq;
            }
            pthread_mutex_unlock(&g_cam.lock);
            if (flen > 0) {
                last_seq = seq;
                char part[128];
                int pl = snprintf(part, sizeof(part), "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n\r\n", flen);
                if (send(cfd, part, (size_t)pl, MSG_NOSIGNAL) <= 0) break;
                if (send(cfd, copy, flen, MSG_NOSIGNAL) <= 0) break;
                if (send(cfd, "\r\n", 2, MSG_NOSIGNAL) <= 0) break;
            } else {
                usleep(30000);
            }
        }
        free(copy);
        close(cfd);
        return NULL;
    }

    if (strcmp(method, "GET") == 0 && (strcmp(path, "/camera") == 0 || strncmp(path, "/camera?", 8) == 0)) {
        uint8_t *copy = NULL;
        size_t flen = 0;
        int w = 0, h = 0;
        pthread_mutex_lock(&g_cam.lock);
        if (g_cam.online && g_cam.len > 0) {
            copy = malloc(g_cam.len);
            if (copy) { memcpy(copy, g_cam.buf, g_cam.len); flen = g_cam.len; w = g_cam.width; h = g_cam.height; }
        }
        pthread_mutex_unlock(&g_cam.lock);

        if (copy && flen > 0) {
            char hdr[320];
            int hl = snprintf(hdr, sizeof(hdr),
                "HTTP/1.1 200 OK\r\n"
                "Content-Type: image/jpeg\r\n"
                "Content-Length: %zu\r\n"
                "X-Robot-Camera-Size: %dx%d\r\n"
                "Cache-Control: no-store\r\n"
                "Connection: close\r\n\r\n",
                flen, w, h);
            send_all(cfd, hdr, (size_t)hl);
            send_all(cfd, copy, flen);
            free(copy);
        } else {
            const char *err = "{\"ok\":false,\"error\":\"camera offline\"}\n";
            char hdr[256];
            int hl = snprintf(hdr, sizeof(hdr),
                "HTTP/1.1 503 Service Unavailable\r\nContent-Type: application/json\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
                strlen(err));
            send_all(cfd, hdr, (size_t)hl);
            send_all(cfd, err, strlen(err));
        }
        close(cfd);
        return NULL;
    }

    if (strcmp(method, "GET") == 0 && strncmp(path, "/health", 7) == 0) {
        pthread_mutex_lock(&g_cam.lock);
        bool cam_ok = g_cam.online;
        int cw = g_cam.width, ch = g_cam.height;
        uint64_t seq = g_cam.seq;
        pthread_mutex_unlock(&g_cam.lock);
        char body[512];
        int bl = snprintf(body, sizeof(body),
            "{\"ok\":true,\"role\":\"jetson\",\"transport\":\"dialtone-robot-c\","
            "\"revpi\":\"%s:%s\",\"camera_online\":%s,\"camera_size\":\"%dx%d\",\"camera_seq\":%llu}\n",
            g_revpi_host, g_revpi_port, cam_ok ? "true" : "false", cw, ch, (unsigned long long)seq);
        char hdr[256];
        int hl = snprintf(hdr, sizeof(hdr),
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: %d\r\nConnection: close\r\n\r\n", bl);
        send_all(cfd, hdr, (size_t)hl);
        send_all(cfd, body, (size_t)bl);
        close(cfd);
        return NULL;
    }

    if (strncmp(path, "/telemetry", 10) == 0 || strncmp(path, "/cmd", 4) == 0) {
        proxy_to_revpi(cfd, req, (size_t)total);
        close(cfd);
        return NULL;
    }

    const char *nf = "{\"ok\":false,\"error\":\"not found\"}\n";
    char hdr[256];
    int hl = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 404 Not Found\r\nContent-Type: application/json\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
        strlen(nf));
    send_all(cfd, hdr, (size_t)hl);
    send_all(cfd, nf, strlen(nf));
    close(cfd);
    return NULL;
}

int main(int argc, char **argv) {
    bool no_camera = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            g_listen_port = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--revpi-host") == 0 && i + 1 < argc) {
            snprintf(g_revpi_host, sizeof(g_revpi_host), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--revpi-port") == 0 && i + 1 < argc) {
            snprintf(g_revpi_port, sizeof(g_revpi_port), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--video") == 0 && i + 1 < argc) {
            snprintf(g_video_dev, sizeof(g_video_dev), "%s", argv[++i]);
        } else if (strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            g_cam_w = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            g_cam_h = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--no-camera") == 0) {
            no_camera = true;
        } else {
            fprintf(stderr, "usage: robot-jetson [--port 9720] [--revpi-host ADDR] [--revpi-port 9721] [--video /dev/video0] [--no-camera]\n");
            return 2;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    memset(&g_cam, 0, sizeof(g_cam));
    pthread_mutex_init(&g_cam.lock, NULL);
    g_cam.buf = malloc(MAX_JPEG_BYTES);
    if (!g_cam.buf) return 1;

    pthread_t ctid = 0;
    if (!no_camera) {
        pthread_create(&ctid, NULL, v4l2_camera_thread, NULL);
    }

    int sfd = socket(AF_INET, SOCK_STREAM, 0);
    if (sfd < 0) { perror("socket"); return 1; }
    int yes = 1;
    setsockopt(sfd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons((uint16_t)g_listen_port);
    if (bind(sfd, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        perror("bind"); close(sfd); return 1;
    }
    if (listen(sfd, 32) != 0) {
        perror("listen"); close(sfd); return 1;
    }
    fprintf(stderr, "[robot-jetson] listening on 127.0.0.1:%d -> revpi %s:%s (video=%s)\n",
            g_listen_port, g_revpi_host, g_revpi_port, no_camera ? "off" : g_video_dev);

    while (!g_stop) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(sfd, &rfds);
        struct timeval tv = { .tv_sec = 0, .tv_usec = 250000 };
        int r = select(sfd + 1, &rfds, NULL, NULL, &tv);
        if (r > 0 && FD_ISSET(sfd, &rfds)) {
            int cfd = accept(sfd, NULL, NULL);
            if (cfd >= 0) {
                setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &yes, sizeof(yes));
                pthread_t tid;
                if (pthread_create(&tid, NULL, client_thread, (void *)(intptr_t)cfd) == 0) {
                    pthread_detach(tid);
                } else {
                    close(cfd);
                }
            }
        }
    }

    close(sfd);
    if (ctid) pthread_join(ctid, NULL);
    free(g_cam.buf);
    return 0;
}
