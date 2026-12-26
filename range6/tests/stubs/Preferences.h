struct Preferences{
bool begin(const char*,bool){return false;}void end(){}
int getBytesLength(const char*){return 0;}
int getBytes(const char*,void*,int){return 0;}
int putBytes(const char*,void*,int){return 0;}
};
