struct Bus{
 uint8_t mem[256]={},r=0; void beginTransmission(int){} void write(int i){r=i;}
 size_t write(const uint8_t*b,size_t n){memcpy(mem+r,b,n);return n;}
 int endTransmission(bool stop=true){return !stop&&getenv("FAIL")?2:0;}
 int requestFrom(uint8_t,size_t){return 1;} int available(){return 1;}
 int read(){return (getenv("BAD")&&r==0x20)?9:mem[r];}
 void begin(int,int,int){}void setTimeOut(int){}
} Wire;
