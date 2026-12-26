#define main legacy
#include "protocol.cpp"
#undef main
int main(){
 lancer();seed();known=oa::match();cmd("fast5");assert(!oa::range6);
 cmd("range6");assert(oa::range6&&fastMode);cmd("limit 120");cmd("arm");assert(actif);
 cmd("move 0 18.4 0 0 0 0");assert(running&&dstP[1]>14&&dstP[1]<15);finish();
 cmd("move 0 0 0 0 0 0");finish();
 cmd("move 11.3 18.4 23.6 17.1 11.3 8.1");assert(running&&dstP[2]<23.6);finish();
 cmd("move 0 0 0 0 0 0");finish();rail(120);
 cmd("step5 0 0 14 0 0 0");assert(!running);
 cmd("stop");assert(fault);puts("Range6 OK");
}
