#pragma once
// Dimensions of the Bahrain grandstands, in the frame of bh_track.h.
// Measured: bay length, tower positions, roof outline and tip spacing from a November 2017 satellite photograph, registered on the
// painted start line (x = 246). Heights and setbacks from clip frame 167 through the solved camera in meter.cpp:
// facade lines and lamp rows agree to about .3 m, the roof to about .5 m. Tower heights above the roof are good to about 1 m. Shapes of trusses, towers, boxes and end stairs from a 2010 and a 2024 photograph.
// Authored: row count and spacing (chosen to give the published 10,500 seats), entrances, interiors, rear of the building,
// and the sections of the Turn 1 and University stands, whose outlines are OpenStreetMap footprints (ODbL).
#include "scene.h"
#include "bh_track.h"
#include <functional>
namespace bh{namespace standplan{
// ---- main stand: eight bays, one wind tower in the middle of each
constexpr int BAYS=8;
constexpr float BAY=45.15f,HALF=BAY*.5f,FIRST=39.5f;          // x of the first tower
constexpr float END0=-18.6f,END1=17.6f;                       // ends of the roof, from the first and the last tower; END1 is also the east end wall
constexpr float BOWL0=-4.70f;                                 // west end wall. Seats, terrace and boxes stop at the first tower and only the roof goes on: tracked over frames 0-120, good to about 1 m
constexpr float ROW=.80f,SEAT=.55f,AISLE=1.30f,RISE=.47f;
constexpr float WALL_Y=21.00f,ROW_Y=21.35f,ROW_Z=4.60f;       // face of the front wall, first tread
constexpr int LOW=8,HIGH=10,ROWS=LOW+HIGH;
constexpr float WALK_Y=ROW_Y+LOW*ROW,WALK=1.60f,WALK_Z=ROW_Z+LOW*RISE;
constexpr float HIGH_Y=WALK_Y+WALK,HIGH_Z=WALK_Z+.80f;
constexpr float TERR_Y=HIGH_Y+HIGH*ROW,TERR_Z=13.86f,BOX_Y=39.70f;
constexpr float SHIFT=-4.65f;                                 // stairs measured at x 131, 147, 162 and 177 in frames 167-254: the seating is cut this far west of the building bays
constexpr float DOOR=3.00f;constexpr int DOOR_ROWS=4;          // entrance in the upper tier
constexpr float POST=4.20f,POST_Y0=39.95f,POST_Y1=46.80f,GAP0=4.65f,GAP1=3.30f;   // the gap between the boxes runs from -GAP0 to GAP1: its +x columns stand inside the building
inline float rowY(int r){return r<LOW?ROW_Y+r*ROW:HIGH_Y+(r-LOW)*ROW;}
inline float rowZ(int r){return r<LOW?ROW_Z+r*RISE:HIGH_Z+(r-LOW)*RISE;}
struct Section{float a,b;float first;int seats;float door;};  // a..b with the stairs at b; entrance centre
inline std::vector<Section> sections(float u0,float u1){       // three to a bay, cut at the end walls
    std::vector<Section> out;const float e[4]={SHIFT-HALF,SHIFT-HALF+BAY/3,SHIFT-HALF+2*BAY/3,SHIFT+HALF};
    for(int i=0;i<3;i++){float a=std::max(e[i],u0),b=std::min(e[i+1],u1);if(b-a<4)continue;const bool last=b<e[i+1]-.01f;
        float room=b-a-AISLE;int n=int(room/SEAT+.01f);out.push_back({a,b,a+(room-n*SEAT)*.5f+SEAT*.5f,n,b-a<10?1e9f:(a+b-AISLE)*.5f});(void)last;}
    return out;
}
inline bool blocked(const Section& s,int row,float u){return row>=LOW&&row<LOW+DOOR_ROWS&&std::fabs(u-s.door)<DOOR*.5f+.12f+SEAT*.5f;}
inline float lo(int bay){return bay==0?BOWL0:SHIFT-HALF;}
inline float hi(int bay){return bay==BAYS-1?END1:SHIFT+HALF;}
inline int variant(int bay){return bay==0?1:bay==BAYS-1?2:bay==1?3:0;}
// The front wall sinks towards the west end, with a ramped gangway behind it in place of the first row. Measured in frames 20, 60 and 120.
constexpr float RAMP_Z=3.60f,RAMP_X0=35.f,RAMP_X1=FIRST+BAY+BAY/6+SHIFT;
inline float frontZ(float x){return RAMP_Z+(ROW_Z-RAMP_Z)*std::clamp((x-RAMP_X0)/(RAMP_X1-RAMP_X0),0.f,1.f);}
inline bool gangway(int bay,float u){return FIRST+bay*BAY+u<RAMP_X1-.01f;}
// ---- Turn 1 and University stands. Measured on clip frames 886-959 put together, from the two ends of each mapped outline:
// nine bays of 7.55 m in 68 m, a lamp on every rafter 7.8 m above the front deck, crowd top 5.2 m above it, roof 8.9 m at the
// front and 7.1 m at the back. Frames 1249-1328 show the same roof and lamps at Turn 1.
// `deck` is the height of the front deck. At University it is measured from the TV camera of that shot, so it is written as a height
// above the ground at that camera; provisional (within about 1 m) until the camera tilt is final. Turn 1 follows the climb of the
// ground bay by bay, which is authored: the clip does not show whether its rows are level.
constexpr float RB=68.f/9;constexpr int R_ROWS=15;constexpr float R_Y=2.10f,R_Z=2.40f,R_RISE=.30f,R_BACK=R_Y+R_ROWS*ROW,R_AISLE=1.32f;
constexpr float ROOF_Y0=1.60f,ROOF_Y1=17.90f;inline float roofZ(float y){return R_Z+8.90f-(y-ROOF_Y0)*(1.80f/(ROOF_Y1-ROOF_Y0));}   // top of the rafters
inline int rowSeats(int bay){return bay%2?13:11;}               // an aisle at the start of every second bay
inline float rowStart(int bay){return bay%2?.48f:R_AISLE+.34f;}
inline float cameraGround(){return ground(638.4f,-133.1f);}
struct Roofed{const char* name;int id;V o;float yaw;int bays;float deck;float z()const{return deck-R_Z;}
    float at(int k)const{return id==40?ground(o.x+std::cos(yaw)*k*RB,o.y+std::sin(yaw)*k*RB):0.f;}              // extra height at rafter k
    float slope(int bay)const{return (at(bay+1)-at(bay))/RB;}
    float rise(float u)const{const int b=std::clamp(int(std::floor(u/RB)),0,bays-1);return at(b)+slope(b)*std::clamp(u-b*RB,0.f,RB);}};
inline const std::vector<Roofed>& roofed(){
    static const std::vector<Roofed> r=[]{std::vector<Roofed> q;
        auto add=[&](const char* n,int id,V a,V b,float deck){V d=b-a;int k=int(std::lround(len(d)/RB));V m=(a+b)*.5f-unit(d)*(k*RB*.5f);q.push_back({n,id,m,std::atan2(d.y,d.x),k,deck});};
        add("Turn 1",40,{526.3f,27.5f,0},{730.1f,28.0f,0},2.40f);                 // front edge, along the row
        add("University 1",41,{754.9f,-100.6f,0},{747.5f,-168.6f,0},cameraGround()+3.41f);
        add("University 2",42,{754.7f,-183.0f,0},{747.2f,-251.1f,0},cameraGround()+4.71f);
        add("University 3",43,{754.0f,-263.9f,0},{746.9f,-332.1f,0},cameraGround()+8.01f);return q;}();
    return r;
}
inline bool litFrame(int id,int k){return id==41?k==1||k==3||k==6||k==8:k%2==1;}    // rafters whose rear struts are floodlit; University 3 follows the pattern of the others
}}
