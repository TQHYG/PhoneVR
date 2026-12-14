#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <atomic>
#include <random>
#include "tag_yaw_anchor.h"

extern "C" {
#include "apriltag.h"
#include "tag36h11.h"
#include "common/image_u8.h"
}
using namespace phonevr;
using namespace phonevr::tagyaw;

struct World {
    int sensorOrientation = 90;
    int sign = 1;
    double fx = 502.0;
    double tagYawDeg = 20;
    bool tagVisible = true;
    double tagPos[3] = {0.1, 0.05, -0.6};
    double tagSize = 0.08;
    int tagId = 0;
};
World W;
image_u8_t *g_tag = nullptr;

static void RyM(double a, double r[9]) { double c = cos(a), s = sin(a); double t[9] = {c,0,s,0,1,0,-s,0,c}; for (int i=0;i<9;i++) r[i]=t[i]; }

struct FakeCamera {
    struct Info { int width=0,height=0; double focalPx=0; int sensorOrientation=90; bool timestampRealtime=false; };
    Info info_;
    bool open_ = false;
    bool open(int w, int h) { info_.width=w; info_.height=h; info_.focalPx=W.fx; info_.sensorOrientation=W.sensorOrientation; open_=true; return true; }
    void close() { open_=false; }
    const Info &info() const { return info_; }
    bool waitFrame(int, std::vector<uint8_t> &luma, int &stride) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        int w = info_.width, h = info_.height;
        luma.assign((size_t)w*h, 140);
        stride = w;
        if (!W.tagVisible) return true;
        // truth: head identity. camera in world:
        double Rhc[9]; headFromCamera(W.sensorOrientation, W.sign, Rhc);
        double Rwc[9]; for (int i=0;i<9;i++) Rwc[i]=Rhc[i];   // R_wh = I
        double Ry20[9]; RyM(W.tagYawDeg*M_PI/180, Ry20);
        double base[9] = {1,0,0, 0,-1,0, 0,0,-1};
        double Rwt[9]; mul3(Ry20, base, Rwt);
        double n[3] = {Rwt[2], Rwt[5], Rwt[8]};
        double *P0 = W.tagPos;
        double cell = W.tagSize/8.0;
        int tw = g_tag->width;
        for (int y=0;y<h;y++) for (int x=0;x<w;x++) {
            double acc=0; int cnt=0;
            for (int sy=0;sy<2;sy++) for (int sx=0;sx<2;sx++) {
                double dc[3] = {(x+0.25+0.5*sx - w/2.0)/W.fx, (y+0.25+0.5*sy - h/2.0)/W.fx, 1};
                double dw[3]; for (int i=0;i<3;i++) dw[i]=Rwc[i*3]*dc[0]+Rwc[i*3+1]*dc[1]+Rwc[i*3+2]*dc[2];
                double nd = n[0]*dw[0]+n[1]*dw[1]+n[2]*dw[2];
                double v = 140;
                if (std::fabs(nd) > 1e-9) {
                    double t = (n[0]*P0[0]+n[1]*P0[1]+n[2]*P0[2])/nd;
                    if (t>0) {
                        double hit[3]={t*dw[0]-P0[0],t*dw[1]-P0[1],t*dw[2]-P0[2]};
                        double X=Rwt[0]*hit[0]+Rwt[3]*hit[1]+Rwt[6]*hit[2];
                        double Y=Rwt[1]*hit[0]+Rwt[4]*hit[1]+Rwt[7]*hit[2];
                        double u=X/cell+tw/2.0, vv=Y/cell+tw/2.0;
                        if (u>=0&&u<tw&&vv>=0&&vv<tw) v = g_tag->buf[(int)vv*g_tag->stride+(int)u];
                    }
                }
                acc+=v; cnt++;
            }
            luma[(size_t)y*w+x]=(uint8_t)(acc/cnt);
        }
        return true;
    }
};

static double nowS() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

static double filterYawErrDeg(HeadOrientationFilter &f) {
    auto s = f.rawState();
    double R[9]; quatToMat(s.q, R);
    return atan2(R[2]-R[6], R[0]+R[8]) * 180/M_PI;   // truth = identity
}

struct Feeder {
    HeadOrientationFilter &f; std::atomic<bool> run{true}; std::atomic<double> gy{0}; std::thread th;
    explicit Feeder(HeadOrientationFilter &ff) : f(ff) {
        th = std::thread([this]{
            std::mt19937 rng(1); std::normal_distribution<double> nd(0, 0.0005);
            int64_t ts = 1000000000LL;
            while (run) {
                f.onAccelerometer(nd(rng)*10, 9.80665 + nd(rng)*10, nd(rng)*10);
                f.onGyroscope(nd(rng), gy.load()*M_PI/180 + nd(rng), nd(rng), ts);
                ts += 5000000;
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        });
    }
    ~Feeder() { run = false; th.join(); }
};

static bool scenario(int orient, int sign, double driftDeg, bool verbose) {
    W.sensorOrientation = orient; W.sign = sign; W.tagVisible = true;
    HeadOrientationFilter::Config fc; fc.maxYawCorrectionRateDps = 6.0;
    HeadOrientationFilter filter(fc);
    Feeder feeder(filter);
    TagYawAnchorT<FakeCamera>::Config ac;
    ac.burstPeriodSec = 0.8; ac.retrySec = 0.8; ac.scanPeriodSec = 0.5; ac.burstSec = 0.5; ac.settleFrames = 2; ac.gain = 0.5;
    TagYawAnchorT<FakeCamera> anchor(ac);
    anchor.start(&filter, [sign]{ return sign; });
    double t0 = nowS();
    while (!anchor.hasReference() && nowS() - t0 < 15) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (!anchor.hasReference()) { printf("  orient %d sign %+d: NO REFERENCE\n", orient, sign); return false; }
    // inject yaw drift: gyro pulse about up
    feeder.gy = driftDeg;   // 1 s at driftDeg deg/s
    std::this_thread::sleep_for(std::chrono::seconds(1));
    feeder.gy = 0;
    double injected = filterYawErrDeg(filter);
    double t1 = nowS(); double err = injected;
    while (nowS() - t1 < 25) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        err = filterYawErrDeg(filter);
        if (std::fabs(err) < 0.5) break;
    }
    anchor.stop();
    bool ok = std::fabs(err) < 1.0 && std::fabs(injected) > 3;
    printf("  orient %3d sign %+d: injected %+6.2f deg -> after %.1f s %+6.2f deg  (%d corrections)  %s\n", orient, sign, injected, nowS()-t1, err, anchor.correctionsApplied(), ok ? "OK" : "FAIL");
    return ok;
}

int main() {
    apriltag_family_t *fam = tag36h11_create();
    g_tag = apriltag_to_image(fam, 0);
    printf("tag image %dx%d\n", g_tag->width, g_tag->height);
    // oracle check of head_from_camera with an independent construction
    for (int o : {0,90,180,270}) for (int s : {1,-1}) {
        double c[9]; cameraInDevice(o, c);
        double xd[3] = {0,1,0}, yd[3] = {-1,0,0}, zd[3] = {0,0,1};
        if (s < 0) { xd[1] = -1; yd[0] = 1; }
        double R[9];
        for (int col=0; col<3; col++) for (int i=0;i<3;i++) R[i*3+col] = c[0*3+col]*xd[i] + c[1*3+col]*yd[i] + c[2*3+col]*zd[i];
        double Rhc[9]; headFromCamera(o, s, Rhc);
        double d=0; for (int i=0;i<9;i++) d += fabs(R[i]-Rhc[i]);
        if (d > 1e-9) { printf("head_from_camera mismatch orient %d sign %d\n", o, s); return 1; }
        if (!(fabs(Rhc[8]+1) < 1e-9 || fabs(Rhc[8]-0) < 1e-9)) {}
    }
    printf("head_from_camera oracle ok\n");
    bool all = true;
    for (int o : {90, 0, 180, 270}) for (int s : {1, -1}) all &= scenario(o, s, o==90 ? 10 : -14, false);
    printf(all ? "ALL OK\n" : "SOME FAILED\n");
    return all ? 0 : 1;
}
