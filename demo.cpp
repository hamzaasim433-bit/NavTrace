// Windows SDK. Render the actual logged course at 10 Hz with Media Foundation.
#define NOMINMAX
#include <windows.h>
#include <mfapi.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <wrl/client.h>
#include <algorithm>
#include <fstream>
#include <sstream>
#include <vector>
#include <cmath>
#include <iostream>
#pragma comment(lib,"mfplat")
#pragma comment(lib,"mfreadwrite")
#pragma comment(lib,"mfuuid")
#pragma comment(lib,"ole32")
#pragma comment(lib,"gdi32")
#pragma comment(lib,"user32")
using namespace Microsoft::WRL;
using namespace std;
void ok(HRESULT h){if(FAILED(h)){cerr<<hex<<h<<endl;exit(1);}}
const int W=1280,H=800;
const auto mint=RGB(91,239,198),white=RGB(240,249,255),gray=RGB(158,184,207),orange=RGB(255,180,92),bg=RGB(8,21,31);
HDC dc;
void label(int x,int y,int sz,string s,COLORREF color){
 auto f=CreateFontA(-sz,0,0,0,sz>=30?650:450,0,0,0,DEFAULT_CHARSET,0,0,ANTIALIASED_QUALITY,0,"Segoe UI");
 auto old=SelectObject(dc,f); SetTextColor(dc,color);TextOutA(dc,x,y,s.c_str(),int(s.size())); SelectObject(dc,old);DeleteObject(f);
}
void line(int x,int y,int a,int b,int width,COLORREF color){
 auto pen=CreatePen(PS_SOLID,width,color);auto old=SelectObject(dc,pen);
 MoveToEx(dc,x,y,NULL);LineTo(dc,a,b);SelectObject(dc,old);DeleteObject(pen);
}
int X(double x){return int(640+56*x);}
int Y(double y){return int(388-56*y);}
void disk(double x,double y,double r,COLORREF color){
 auto brush=CreateSolidBrush(color);auto old=SelectObject(dc,brush);
 Ellipse(dc,X(x-r),Y(y+r),X(x+r),Y(y-r));SelectObject(dc,old);DeleteObject(brush);
}
struct Row{double x,y,h,v,w,r,f,d;};
string fmt(double n){char b[40];sprintf_s(b,"%.2f",n);return b;}
int main(){
 vector<Row> rows,obs;
 for(auto file:{"events.csv","disks.csv"}){
  ifstream stream(file); string s;
  while(getline(stream,s)){
   if(s.rfind("86,",0)!=0)continue;
   replace(s.begin(),s.end(),',',' ');istringstream in(s);int run,t; Row a{};
   in>>run;
   if(file[0]=='e'){ in>>t>>a.x>>a.y>>a.h>>a.v>>a.w>>a.r>>a.f>>a.d;rows.push_back(a); }
   else{in>>a.x>>a.y>>a.r;obs.push_back(a);}
  }
 }
 if(rows.size()!=224||obs.size()!=15)return 2;
 ok(CoInitializeEx(nullptr,COINIT_MULTITHREADED));ok(MFStartup(MF_VERSION));
 ComPtr<IMFSinkWriter> sink;
 ok(MFCreateSinkWriterFromURL(L"NavTrace-Demo.mp4",nullptr,nullptr,&sink));
 auto type=[](GUID format){
  ComPtr<IMFMediaType> m;ok(MFCreateMediaType(&m));
  ok(m->SetGUID(MF_MT_MAJOR_TYPE,MFMediaType_Video));ok(m->SetGUID(MF_MT_SUBTYPE,format));
  ok(MFSetAttributeSize(m.Get(),MF_MT_FRAME_SIZE,W,H));ok(MFSetAttributeRatio(m.Get(),MF_MT_FRAME_RATE,10,1));
  ok(MFSetAttributeRatio(m.Get(),MF_MT_PIXEL_ASPECT_RATIO,1,1));ok(m->SetUINT32(MF_MT_INTERLACE_MODE,MFVideoInterlace_Progressive));return m;
 };
 auto out=type(MFVideoFormat_H264),input=type(MFVideoFormat_RGB32);
 ok(out->SetUINT32(MF_MT_AVG_BITRATE,3800000));DWORD id;
 ok(sink->AddStream(out.Get(),&id));ok(sink->SetInputMediaType(id,input.Get(),nullptr));ok(sink->BeginWriting());
 dc=CreateCompatibleDC(NULL);BITMAPINFO info{};info.bmiHeader={sizeof(BITMAPINFOHEADER),W,H,1,32,BI_RGB};
 void* bits;auto bmp=CreateDIBSection(dc,&info,DIB_RGB_COLORS,&bits,NULL,0);SelectObject(dc,bmp);
 SetBkMode(dc,TRANSPARENT);SelectObject(dc,GetStockObject(NULL_PEN));auto brush=CreateSolidBrush(bg);
 RECT rect{0,0,W,H};
 for(int j=0;j<283;j++){
  int i=clamp(j-20,0,223);Row a=rows[i];
  FillRect(dc,&rect,brush);
  label(52,30,42,"NavTrace   /   Course 86",white);
  label(876,45,22,"CUSTOM SIMULATION    /    10 Hz",mint);
  for(int k=-10;k<=10;k++)line(X(k),122,X(k),654,1,RGB(24,46,61));
  for(int k=-4;k<=4;k++)line(64,Y(k),1216,Y(k),1,RGB(24,46,61));
  for(auto d:obs){disk(d.x,d.y,d.r,RGB(106,142,161));disk(d.x,d.y,d.r-.035,RGB(35,61,78));}
  disk(7,0,.32,orange);disk(7,0,.26,bg);disk(7,0,.08,orange);
  label(X(7)-24,Y(0)+26,18,"GOAL",orange);
  for(int k=1;k<=i;k++)line(X(rows[k-1].x),Y(rows[k-1].y),X(rows[k].x),Y(rows[k].y),5,mint);
  disk(a.x,a.y,.23,mint);line(X(a.x),Y(a.y),X(a.x+.22*cos(a.h)),Y(a.y+.22*sin(a.h)),4,bg);
  label(55,672,23,fmt(i*.1)+" s      /      Speed "+fmt(a.v)+" m/s      /      Nearest return "+fmt(a.r)+" m      /      Goal "+fmt(a.d)+" m",gray);
  string note=i<45?"Can the robot finish the course that stopped it last time?":
     i<134?"LiDAR updates the map. A* replans every half second.":
     i<165?"The controller slows down for sharp turns near obstacles.":
     i<223?"Past the previous stall at 16.5 seconds. The path stays open.":
     "Goal reached in 22.3 s. All 125 benchmark courses completed.";
  label(55,718,32,note,mint);
  GdiFlush();ComPtr<IMFMediaBuffer> buf;ok(MFCreateMemoryBuffer(W*H*4,&buf));BYTE* p;
  ok(buf->Lock(&p,nullptr,nullptr));memcpy(p,bits,W*H*4);buf->Unlock();buf->SetCurrentLength(W*H*4);
  ComPtr<IMFSample> sample;ok(MFCreateSample(&sample));sample->AddBuffer(buf.Get());sample->SetSampleTime(j*1000000LL);sample->SetSampleDuration(1000000);
  ok(sink->WriteSample(id,sample.Get()));
 }
 ok(sink->Finalize());sink.Reset();
 ComPtr<IMFAttributes> attr;ok(MFCreateAttributes(&attr,1));attr->SetUINT32(MF_SOURCE_READER_ENABLE_VIDEO_PROCESSING,TRUE);ComPtr<IMFSourceReader> reader;ok(MFCreateSourceReaderFromURL(L"NavTrace-Demo.mp4",attr.Get(),&reader));
 ComPtr<IMFMediaType> rgb;ok(MFCreateMediaType(&rgb));rgb->SetGUID(MF_MT_MAJOR_TYPE,MFMediaType_Video);rgb->SetGUID(MF_MT_SUBTYPE,MFVideoFormat_RGB32);
 ok(reader->SetCurrentMediaType(MF_SOURCE_READER_FIRST_VIDEO_STREAM,nullptr,rgb.Get()));
 int count=0;
 for(;;){
  DWORD flags;ComPtr<IMFSample> s;ok(reader->ReadSample(MF_SOURCE_READER_FIRST_VIDEO_STREAM,0,nullptr,&flags,nullptr,&s));
  if(flags&MF_SOURCE_READERF_ENDOFSTREAM)break;
  if(!s)continue;
  if(count==185||count==270){
   ComPtr<IMFMediaBuffer> b;ok(s->ConvertToContiguousBuffer(&b));BYTE* p;DWORD n;ok(b->Lock(&p,nullptr,&n));
   ofstream preview(to_string(count)+".rgb",ios::binary);preview.write((char*)p,n);b->Unlock();
  }
  ++count;
 }
 cout<<"Decoded frames: "<<count<<endl;return count==283?0:3;
}
