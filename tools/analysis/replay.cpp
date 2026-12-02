#include <cstdio>
#include <cstdlib>
#include "../OpenExo/ExoCode/src/PhasePortrait.h"
// stdin: binary records {uint32 t_us; float theta; uint8 ok} ; stdout: float phase, uint8 valid, uint8 hs
int main(int argc,char**argv){
  PhasePortraitParams p; p.phase_offset_pct = argc>1? atof(argv[1]):0.f;
  if(argc>2) p.alpha=atof(argv[2]); if(argc>3) p.order=atoi(argv[3]);
  PhasePortrait e(p);
  struct __attribute__((packed)) R{unsigned t; float th; unsigned char ok;} r;
  while(fread(&r,sizeof r,1,stdin)==1){
    e.update(r.t,r.th,r.ok);
    float ph=e.phase_pct(); unsigned char v=e.valid(), hs=e.heel_strike();
    fwrite(&ph,4,1,stdout); fwrite(&v,1,1,stdout); fwrite(&hs,1,1,stdout);
  }
}
