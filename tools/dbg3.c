#include "axon_core.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
static uint32_t rng=777; static float fr(void){rng=rng*1664525u+1013904223u;return ((rng>>8)&0xffff)/32768.f-1.f;}
static double T; static axon_t A;
static void cb(void*c,int s,axon_evt_t t,int v,int vel){(void)c;(void)vel; if(t!=AXON_BEND) printf("%.1f ms str%d type%d v%d  pitch=%.2f fc=%.0f tgt=%.0f mov=%d\n",T*1000,s,t,v,A.s[s].pitch/256.0,A.s[s].fc_cur,A.s[s].fc_target,A.s[s].fc_moving);}
int main(int argc,char**argv){
  int mode=atoi(argv[1]);
  axon_init(&A,8000.f,cb,NULL); int st=(mode==1)?3:5; double fs=8000.f*(st>=4?2:1); double ph1=0,ph2=0;
  int N=(int)(1.0*fs);
  for(int i=0;i<N;i++){ double t=i/fs; T=t; float x=0;
    if(mode==1){ // re-pluck
      double f=196; ph1+=6.2831853*f/fs; ph2+=6.2831853*f/fs;
      if(t>0.05){ float e=0.5f*expf(-(t-0.05)/0.6)*(1-expf(-(t-0.05)/0.0015)); for(int h=1;h<=10;h++){ if(f*h>0.42*fs)break; x+=e*0.45f*sinf(h*ph1+0.7*h)/powf(h,1.1f);} }
      if(t>0.40){ float e=0.5f*expf(-(t-0.40)/0.6)*(1-expf(-(t-0.40)/0.0015)); for(int h=1;h<=10;h++){ if(f*h>0.42*fs)break; x+=e*0.45f*sinf(h*ph2+2.0*h)/powf(h,1.1f);} }
    } else { // bend end
      double f= t<0.4?329.63: (t<0.8? 329.63+(370.0-329.63)*(t-0.4)/0.4:370.0); ph1+=6.2831853*f/fs;
      if(t>0.05){ float e=0.5f*expf(-(t-0.05)/2.0)*(1-expf(-(t-0.05)/0.0015)); for(int h=1;h<=10;h++){ if(f*h>0.42*fs)break; x+=e*0.45f*sinf(h*ph1+0.7*h)/powf(h,1.1f);} }
    }
    x+=0.004f*fr()+0.03f; x=floorf(x*2048+.5f)/2048; axon_push(&A,st,x);
    if(mode==1 && i%((int)(0.01*fs))==0 && t>0.35 && t<0.46) printf("  t=%.0f env=%.3f lp=%.3f ratio=%.2f\n",t*1000,A.s[st].env,A.s[st].env_lp,A.s[st].env/A.s[st].env_lp);
  }
}
