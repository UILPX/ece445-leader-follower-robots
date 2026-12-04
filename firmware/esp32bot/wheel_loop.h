#pragma once
#include <stdint.h>
#include <math.h>

// Forward-positive commands, original board signs for absolute goal counts.
struct WheelLoop {
  enum Mode { Off, Sync, Position, Done };
  Mode mode = Off;
  static constexpr int reversalMaxCps = 100;

  bool needsCoast(int left, int right, bool changesDir, bool stopped) const {
    const int request[2]={left,right};
    for (int i=0;i<2;++i) {
      if (changesDir && fabsf(rate[i])>reversalMaxCps) return true;
      if (stopped && request[i] && (request[i]>0 ? rate[i] : -rate[i]) < -reversalMaxCps) return true;
    }
    return false;
  }
  int direction[2] = {};
  int64_t origin[2] = {}, goal[2] = {}, previous[2] = {};
  float rate[2] = {};
  bool reached[2] = {};
  uint32_t lastSample = 0, lastProgress[2] = {};
  bool sampled = false;

  void sample(const int64_t counts[2], uint32_t now) {
    const uint32_t dt = now-lastSample;
    if (sampled && dt < 15) return;
    for (int i=0; i<2; ++i) {
      const int64_t delta = counts[i]-previous[i];
      const float measured = sampled && dt<200 ? float(delta)*(i ? -1000.f : 1000.f)/dt : 0;
      rate[i] += (measured-rate[i])*(float(dt)/(40.f+dt));
      if (direction[i]*(i ? -delta : delta)>0) lastProgress[i]=now;
      previous[i]=counts[i];
    }
    sampled=true;
    lastSample=now;
  }

  void begin(int left, int right, const int64_t counts[2], const int64_t targets[2], uint32_t now) {
    mode=targets ? Position : Sync;
    for (int i=0; i<2; ++i) {
      direction[i]=(i ? right : left)>0 ? 1 : -1;
      origin[i]=counts[i];
      if (targets) goal[i]=targets[i];
      reached[i]=false;
      lastProgress[i]=now;
    }
  }

  // Update low-speed matched wheel travel. A fault releases the session in the caller.
  const char *update(const int64_t counts[2], uint32_t now, int duty[2]) {
    if (mode==Off) return nullptr;
    if (mode==Done) { duty[0]=duty[1]=0; return nullptr; }
    int64_t progress[2];
    for (int i=0; i<2; ++i) {
      const int rawSign=direction[i]*(i ? -1 : 1);
      progress[i]=rawSign*(counts[i]-origin[i]);
      if (mode==Position) {
        const int64_t remain=rawSign*(goal[i]-counts[i]);
        const float lead=fminf(160.f,fmaxf(0.f,direction[i]*rate[i]*.065f));
        if (remain<=lead) reached[i]=true;
      }
      if (!reached[i] && progress[i]<-48) return i ? "right encoder wrong direction" : "left encoder wrong direction";
      if (!reached[i] && now-lastProgress[i]>500) return i ? "right encoder no progress" : "left encoder no progress";
    }
    const int64_t error=progress[0]-progress[1];
    if (error>16 && !reached[1]) duty[1]+=direction[1]*(error>65 ? 3 : error>35 ? 2 : 1);
    if (error < -16 && !reached[0]) duty[0]+=direction[0]*(error < -65 ? 3 : error < -35 ? 2 : 1);
    for (int i=0; i<2; ++i) if (reached[i]) duty[i]=0;
    if (reached[0] && reached[1]) mode=Done;
    return nullptr;
  }
};
