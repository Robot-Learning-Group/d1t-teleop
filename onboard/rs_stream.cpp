// 手先カメラ(RealSense D405)のカラーと深度を 30Hz で TCP に流し続ける(2026-12-08、模倣学習の実演記録用)。
//   ./rs_stream [ポート=5405] [幅=640] [高さ=480] [fps=30] [深度の上限m=1.0] [深度の目盛りmm=1.0] [深度の間引き=2]
// つないできた相手1つへ、フレームごとに次を送る(すべてリトルエンディアン):
//   "RSF3" | uint32 seq | double 送信側の時刻[s] | float 深度1目盛りの長さ[m] | float カラーの fx,fy,cx,cy | float 深度の fx,fy,cx,cy |
//   uint32 幅 | uint32 高さ | uint32 JPEG の長さ | uint32 PNG の長さ | JPEG(カラー, BGR) | PNG(深度 16bit)
// 深度: 0 = 測れなかった。上限より遠い画素も 0 にする(D405 の測れる範囲は 0.07〜0.5m 前後。遠くの雑音を捨てると PNG が小さくなる)。
//   それ以外は加工しない。**カラーと深度は画素が1対1ではない**(640x480 でカラー fx 436、深度 fx 385。視点は同じで、
//   ずれは拡大率と中心だけ)。librealsense の align は Orin NX で 128ms/枚 かかるので使わず、両方の内部パラメータを送る
//   (受け取った側で u_c = fx_c * (u_d - cx_d) / fx_d + cx_c と置き直す)。
// 深度は目盛りを粗くし(既定 1mm。カメラの生値は 0.1mm)、縦横を間引いて(既定 1/2 = 320x240)送る。送る「深度1目盛りの長さ」と
//   深度の fx,fy,cx,cy は、粗くした後・間引いた後の値。
//   理由: 回線が 100Mbps で、D1 の通知(DDS)と同じ線を通る。近くの物が画面いっぱいに写ると深度の PNG が大きくなり
//   (遠景 15〜45KB → 近距離は数百KBの見込み)、回線があふれて D1 の通知が届かなくなる疑い(12/8、近距離の記録を始めると
//   D1 の通知が 0.3 秒ずつ途切れた)。間引き後は最悪でも 154KB/枚(= 37Mbps)に収まる。
// このPCとの回線は 100Mbps。深度を生(614KB/枚)で送ると 17fps に落ちた。PNG(圧縮1)にして送る。
#include <librealsense2/rs.hpp>
#include <opencv2/opencv.hpp>
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <signal.h>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <vector>

static volatile sig_atomic_t g_stop = 0;
static void on_term(int) { g_stop = 1; }

// フレームを1組取る。2秒来なければ false(3回続いたらカメラを立ち上げ直す。12/8: 起動直後に1度止まったことがある)
static bool grab(rs2::pipeline& pipe, const rs2::config& cfg, rs2::frameset& fr, int& misses) {
    if (pipe.try_wait_for_frames(&fr, 2000)) { misses = 0; return true; }
    std::cout << "no frame for 2 s (" << ++misses << ")" << std::endl;
    if (misses >= 3) { std::cout << "restarting the camera" << std::endl; pipe.stop(); pipe.start(cfg); misses = 0; }
    return false;
}

static bool send_all(int fd, const void* p, size_t n) {
    const char* c = static_cast<const char*>(p);
    while (n > 0) {
        ssize_t k = send(fd, c, n, MSG_NOSIGNAL);
        if (k <= 0) return false;
        c += k; n -= k;
    }
    return true;
}

int main(int argc, char** argv) try {
    int port = argc > 1 ? atoi(argv[1]) : 5405, W = argc > 2 ? atoi(argv[2]) : 640, H = argc > 3 ? atoi(argv[3]) : 480, fps = argc > 4 ? atoi(argv[4]) : 30;
    double far_m = argc > 5 ? atof(argv[5]) : 1.0, unit_mm = argc > 6 ? atof(argv[6]) : 1.0;
    int dec = argc > 7 ? atoi(argv[7]) : 2;
    signal(SIGPIPE, SIG_IGN);
    signal(SIGTERM, on_term);
    signal(SIGINT, on_term);
    rs2::config cfg;
    cfg.enable_stream(RS2_STREAM_COLOR, W, H, RS2_FORMAT_BGR8, fps);
    cfg.enable_stream(RS2_STREAM_DEPTH, W, H, RS2_FORMAT_Z16, fps);
    rs2::pipeline pipe;
    auto prof = pipe.start(cfg);
    float scale = prof.get_device().first<rs2::depth_sensor>().get_depth_scale();
    auto in = prof.get_stream(RS2_STREAM_COLOR).as<rs2::video_stream_profile>().get_intrinsics();
    auto din = prof.get_stream(RS2_STREAM_DEPTH).as<rs2::video_stream_profile>().get_intrinsics();
    std::cout << "camera " << prof.get_device().get_info(RS2_CAMERA_INFO_NAME) << " " << W << "x" << H << "@" << fps
              << "  depth unit " << scale << " m  fx " << in.fx << " fy " << in.fy << " cx " << in.ppx << " cy " << in.ppy
              << "  (depth fx " << din.fx << " fy " << din.fy << " cx " << din.ppx << " cy " << din.ppy << ")" << std::endl;

    int srv = socket(AF_INET, SOCK_STREAM, 0), one = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = INADDR_ANY; a.sin_port = htons(port);
    if (bind(srv, (sockaddr*)&a, sizeof(a)) || listen(srv, 1)) { perror("bind/listen"); return 1; }
    std::cout << "listening on " << port << std::endl;
    std::vector<int> jq{cv::IMWRITE_JPEG_QUALITY, 90}, pq{cv::IMWRITE_PNG_COMPRESSION, 1};
    const uint16_t far_counts = (uint16_t)std::min(65535.0, far_m / scale);
    const int div = std::max(1, (int)std::lround(unit_mm * 0.001 / scale));
    const float out_scale = scale * div;
    dec = std::max(1, dec);
    std::cout << "depth sent as " << W / dec << "x" << H / dec << ", unit " << out_scale << " m, far limit " << far_m << " m" << std::endl;
    int misses = 0;
    rs2::frameset fr;
    while (!g_stop) {
        // 接続待ちの間もフレームを捨て続ける(古いフレームをためない)
        fd_set fs; int cli = -1;
        while (cli < 0 && !g_stop) {
            grab(pipe, cfg, fr, misses);
            FD_ZERO(&fs); FD_SET(srv, &fs); timeval tv{0, 0};
            if (select(srv + 1, &fs, nullptr, nullptr, &tv) > 0) cli = accept(srv, nullptr, nullptr);
        }
        if (cli < 0) break;
        setsockopt(cli, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        std::cout << "client connected" << std::endl;
        uint32_t seq = 0; bool ok = true; double enc_ms = 0;
        while (ok && !g_stop) {
            if (!grab(pipe, cfg, fr, misses)) continue;
            auto c = fr.get_color_frame(); auto d = fr.get_depth_frame();
            if (!c || !d) continue;
            double t = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
            auto t0 = std::chrono::steady_clock::now();
            cv::Mat cm(H, W, CV_8UC3, (void*)c.get_data());
            cv::Mat dm = cv::Mat(H, W, CV_16UC1, (void*)d.get_data()).clone();
            dm.setTo(0, dm > far_counts);
            if (dec > 1) cv::resize(dm, dm, cv::Size(W / dec, H / dec), 0, 0, cv::INTER_NEAREST);
            if (div > 1) dm = dm / div;   // 整数の割り算(四捨五入)。0 は 0 のまま
            std::vector<uchar> jb, pb;
            cv::imencode(".jpg", cm, jb, jq);
            cv::imencode(".png", dm, pb, pq);
            enc_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            uint32_t w = W, h = H, jl = jb.size(), pl = pb.size();
            float k[8] = {in.fx, in.fy, in.ppx, in.ppy, din.fx / dec, din.fy / dec, din.ppx / dec, din.ppy / dec};
            ok = send_all(cli, "RSF3", 4) && send_all(cli, &seq, 4) && send_all(cli, &t, 8) && send_all(cli, &out_scale, 4) && send_all(cli, k, 32)
                 && send_all(cli, &w, 4) && send_all(cli, &h, 4) && send_all(cli, &jl, 4) && send_all(cli, &pl, 4)
                 && send_all(cli, jb.data(), jl) && send_all(cli, pb.data(), pl);
            if (++seq % 150 == 0) { std::cout << "sent " << seq << "  encode " << enc_ms / 150 << " ms/frame  jpeg " << jl << " png " << pl << std::endl; enc_ms = 0; }
        }
        close(cli);
        std::cout << "client gone" << std::endl;
    }
    pipe.stop();
    std::cout << "stopped" << std::endl;
    return 0;
} catch (const std::exception& e) { std::cerr << "error: " << e.what() << std::endl; return 1; }
