#include "../esp32bot/wheel_loop.h"
#include <cassert>
#include <cstring>
#include <initializer_list>

int main() {
  WheelLoop loop;
  int64_t counts[2]={1000,-2000};
  int duty[2]={30,30};
  loop.sample(counts,1000);
  loop.begin(30,30,counts,nullptr,1000);
  counts[0]+=55;
  counts[1]-=20;
  loop.sample(counts,1020);
  assert(!loop.update(counts,1020,duty) && duty[1]>30 && duty[0]==30);
  assert(loop.rate[0]>0 && loop.rate[1]>0);
  assert(strcmp(loop.update(counts,1540,duty),"left encoder no progress")==0);

  // The last live frame showed zero PWM while both wheels still rolled forward.
  loop.rate[0]=1155; loop.rate[1]=1863;
  assert(loop.needsCoast(30,-30,true,true));
  assert(!loop.needsCoast(30,30,false,true));
  loop.rate[0]=85; loop.rate[1]=72;
  assert(!loop.needsCoast(30,-30,true,true));
  for (int side : {0,1}) {
    int64_t pos[2]={0,0};
    WheelLoop trace;
    trace.begin(30,-30,pos,nullptr,1000);
    pos[side]=-49;
    assert(strcmp(trace.update(pos,1010,duty),side ? "right encoder wrong direction" : "left encoder wrong direction")==0);
    pos[side]=351;
    int trim[2]={30,-30};
    assert(!trace.update(pos,1020,trim));
    assert(side ? trim[0]>30 : trim[1]<-30);
    pos[side]=0;
    trace.lastProgress[1-side]=1510;
    assert(strcmp(trace.update(pos,1510,duty),side ? "right encoder no progress" : "left encoder no progress")==0);
  }

  for (int leftSign : {-1,1}) {
    for (int rightSign : {-1,1}) {
      WheelLoop target;
      int64_t position[2]={-500,800};
      const int64_t ends[2]={position[0]+leftSign*500,position[1]-rightSign*500};
      int output[2]={30*leftSign,30*rightSign};
      target.sample(position,2000);
      target.begin(output[0],output[1],position,ends,2000);
      position[0]=ends[0]; position[1]=ends[1]+rightSign*60;
      assert(!target.update(position,2010,output) && output[0]==0 && output[1]!=0);
      position[1]=ends[1];
      assert(!target.update(position,2030,output) && target.mode==WheelLoop::Done);
      assert(output[0]==0 && output[1]==0);
      output[0]=output[1]=30;
      assert(!target.update(position,2050,output) && output[0]==0 && output[1]==0);
    }
  }
}
