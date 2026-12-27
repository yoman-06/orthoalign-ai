#pragma once
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <cstddef>
#include <cstdio>
#define IRAM_ATTR
enum {HIGH=1,LOW=0,INPUT_PULLUP,OUTPUT,RISING};
int pin[32]={};void digitalWrite(int i,int a){pin[i]=a;}
int digitalRead(int i){return pin[i];}
void pinMode(int,int){}
int digitalPinToInterrupt(int i){return i;}
void attachInterrupt(int,void(*)(),int){}
void delay(int){}
unsigned long now=0;
unsigned long millis(){return now;}
struct Console{
 void begin(int){} int available(){return 0;}char read(){return 0;}
 void println(const char* s=""){puts(s);} void print(const char*s){::printf("%s",s);}
 template<class ...T> void printf(const char*s,T...a){::printf(s,a...);}
}Serial;
