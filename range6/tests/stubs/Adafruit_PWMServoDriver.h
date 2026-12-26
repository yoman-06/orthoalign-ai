struct Adafruit_PWMServoDriver{
 Adafruit_PWMServoDriver(int){}
 bool begin(){return true;}
 void setPWMFreq(int hz){Wire.mem[0]=0x20; Wire.mem[254]=hz==50?121:0;}
 int setPWM(int c,int a,int b){
    int k=6+4*c;Wire.mem[k]=a;Wire.mem[k+1]=a>>8;
    Wire.mem[k+2]=b;Wire.mem[k+3]=b>>8;return 0;
 }
};
