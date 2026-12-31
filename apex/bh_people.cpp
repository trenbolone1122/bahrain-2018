// Spectators and pit people for Bahrain. The bodies, clothes, hands and faces are the authored meshes of crowd_body.h and
// crowd_head.h; this file adds local dress, team overalls and helmets, and decides who sits where. The people are invented;
// clothes carry no names or logos. The wardrobe, the occupancy and the team colours are read off the race footage by eye.
#include "bh_people.h"
#include "crowd_body.h"
#include "bh_track.h"
#include "bh_barrier.h"
#include <memory>
#include <atomic>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
using namespace crowdgeo;
namespace bh{
namespace{
using crowdgeo::LAP;        // the pose, not the lap length in bh_track.h
using Skull=crowdgeo::Face; // not the wall face in bh_barrier.h
// The footage shows a nearly full stand with small patches of empty blue seats, mostly near the camera end.
constexpr float FULL=.88f,PATCHY=.30f;  // average share of seats taken, and how strongly it varies from place to place
constexpr float RISEN=.10f;             // share of cheering, clapping or filming people who are on their feet at their seat
enum Dress{USUAL,THOBE,ABAYA};
struct Legs{LegSpec s;int dress=USUAL;};
struct Top{UpperSpec s;int dress=USUAL;};
struct Head{HeadSpec s;int dress=USUAL;};

LegSpec leg(int stand,int cut,unsigned col,int tone,unsigned shoe,unsigned sole,unsigned sock,float build,unsigned seed){
    LegSpec a{};Rng r(seed*53u+5u);
    a.stand=stand;a.cut=cut;a.col=col;a.tone=tone;a.shoe=shoe;a.sole=sole;a.sock=sock;a.build=build;a.seed=seed;
    for(int i=0;i<2;i++){
        a.splay[i]=stand?r.in(.10f,.21f):r.in(.07f,.15f);      // knees stay over the person's own half metre
        a.fore[i]=stand?r.in(-.05f,.06f):r.in(-.155f,-.078f);  // seated toes stay behind the chair in front
        a.side[i]=stand?r.in(.010f,.050f):r.in(-.045f,0.f);
        a.toe[i]=r.in(.04f,.22f);
    }
    return a;
}
const std::vector<Legs>& legs(){
    static const std::vector<Legs> v{
        {leg(0,JEANS,0x26334d,-1,0xe8e6e1,0xf0efec,0xe4e4e2,1.00f,1)},
        {leg(0,CHINOS,0x3e434d,-1,0x3f2b1e,0x2c2420,0x3a3a40,1.04f,2)},
        {leg(0,JEANS,0x171b26,-1,0x1b1c1f,0xe9e8e4,0x1f2023,.95f,3)},
        {leg(0,JOGGERS,0x2a2c31,-1,0x7a8087,0xe6e6e3,0xdcdcda,1.02f,4)},
        {leg(0,WIDE,0x1b1d23,-1,0x4a4038,0x8d867a,0x2a2b2f,.98f,5)},
        {leg(0,SHORTS,0x3b3f47,0,0x26334a,0xe8e8e6,0xe6e6e4,1.02f,6)},
        {leg(0,SHORTS,0x2a3348,1,0xdedcd6,0xefeeea,0xe9e9e7,1.00f,7)},
        {leg(0,JEANS,0x1f2a40,-1,0x2a2b2d,0x2a2a2a,0x3a3b3e,1.05f,8)},
        {leg(0,CHINOS,0x1f2125,-1,0x6f2320,0xb9b7b0,0x26272b,.98f,9)},
        {leg(0,CHINOS,0x353a42,-1,0xb9b8b4,0xb5b3ad,0x232428,1.00f,10)},
        {leg(1,JEANS,0x222f48,-1,0xe5e3dd,0xefeeea,0xe4e4e2,1.00f,11)},
        {leg(1,CHINOS,0x33373f,-1,0x35302c,0x2a2624,0x3a3a40,1.03f,12)},
        {leg(1,JEANS,0x202229,-1,0x8c2a28,0xe9e8e4,0x1f2023,.97f,13)},
        {leg(1,JOGGERS,0x2b2f38,-1,0xe0dfdb,0xe6e6e3,0xdcdcda,1.00f,14)},
        {leg(1,WIDE,0x2b2a2c,-1,0x232428,0xe3dccd,0xcfc3b0,.98f,15)},
        {leg(0,CHINOS,0xeeece6,-1,0x4a3021,0x2a2320,0xeae8e2,1.02f,31),THOBE},
        {leg(0,CHINOS,0xeeece6,-1,0x1d1d1f,0x232324,0xe4e2dc,1.00f,32),THOBE},
        {leg(0,CHINOS,0x15161a,-1,0x1c1c1f,0x232324,0x1c1c1f,.97f,33),ABAYA},
        {leg(1,CHINOS,0xeeece6,-1,0x4a3021,0x2a2320,0xeae8e2,1.00f,34),THOBE},
        {leg(1,CHINOS,0x15161a,-1,0x1c1c1f,0x232324,0x1c1c1f,.97f,35),ABAYA}};
    return v;
}
const std::vector<Top>& tops(){         // sex, tone, build, lean, pose, cut, three colours, pattern, pass, watch, seed
    static const std::vector<Top> v{
        {{0,0,1.02f,.06f,LAP,TEE,0x7a1c20,0xb9b5ac,0x1d1f24,BAND,1,1,1}},
        {{0,0,1.16f,.78f,CLASPED,POLO,0x16233a,0x8f959b,0x6b2722,SOLID,0,1,2}},
        {{0,0,.96f,.10f,FILM,SHIRT,0xd8dde2,0x5f7fa8,0x2b3f63,CHECKS,0,4,3}},
        {{1,0,.95f,.05f,CLAP_WIDE,LONGTEE,0x17383a,0x6f7f80,0x102829,SOLID,1,4,4}},
        {{1,0,.98f,.08f,LAP,JACKET,0x15171b,0x4c5056,0x7a2622,PANELS,0,1,5}},
        {{1,0,.93f,-.04f,DRINK,TEE,0xdedbd3,0x27406d,0x7c342c,STRIPES,0,8,6}},
        {{0,1,1.00f,.04f,FOLDED,LONGTEE,0x131417,0x2a2c30,0x9c998f,SOLID,1,0,7}},
        {{0,1,1.06f,.08f,FIST_UP,JACKET,0x33383d,0x15302f,0x131619,YOKE,1,1,8}},
        {{0,1,.95f,.74f,CLASPED,HOODIE,0x20252d,0x676c74,0x15181d,SOLID,0,1,9}},
        {{1,1,.94f,.07f,FILM,LONGTEE,0x8f98ad,0xc3c8d2,0x3a4256,SOLID,0,1,10}},
        {{1,1,.97f,.05f,LAP,SHIRT,0x6a6782,0x9a96ad,0x35324a,PRINT,1,4,11}},
        {{1,1,.92f,.06f,CHEER,TEE,0xe6e4de,0x7d1c22,0x7d1c22,RAGLAN,0,8,12}},
        {{0,2,1.05f,.05f,LAP,LONGTEE,0x1b1d22,0x5a5d62,0x9a5a2a,PANELS,1,1,13}},
        {{0,2,.98f,.07f,CLAP_CLOSED,LONGTEE,0x182947,0xa5882a,0x6f1f22,SASH,0,1,14}},
        {{0,2,1.18f,-.05f,DRINK,SHIRT,0x202834,0x5d6675,0x151a22,PRINT,0,1,15}},
        {{1,2,.97f,.06f,LAP,LONGTEE,0x2f1a2b,0x6e5563,0x1c101a,SOLID,1,4,16}},
        {{1,2,.95f,.09f,SCROLL,LONGTEE,0x16262e,0x6d6a62,0x0f1b21,YOKE,0,1,17}},
        {{1,2,.98f,.05f,CLAP_WIDE,POLO,0x9ea3a8,0x1f3f40,0x20262a,YOKE,1,8,18}},
        {{0,3,1.02f,.05f,CHEER,LONGTEE,0x17191d,0x6b7482,0x22242a,BAND,0,1,19}},
        {{0,3,1.10f,.05f,FOLDED,SHIRT,0x4d5666,0x8b929c,0x1c2b3a,SOLID,1,1,20}},
        {{0,3,.97f,.08f,SCROLL,LONGTEE,0x2b3020,0x7d7c70,0x1a1f12,STRIPES,0,1,21}},
        {{1,3,.96f,.06f,LAP,LONGTEE,0x2a3040,0x5a6274,0x1a1e28,PRINT,0,8,22}},
        {{1,3,.95f,.72f,CLASPED,SHIRT,0x1b2a46,0x7f8ba0,0x4d3f22,CHECKS,1,1,23}},
        {{1,3,.98f,.05f,FILM,JACKET,0x86231f,0x9c9992,0x1b1c20,PANELS,0,4,24}},
        {{0,4,1.03f,.06f,LAP,LONGTEE,0x83817a,0x24272b,0x6b2422,STRIPES,1,1,25}},
        {{0,4,.99f,.08f,POINTING,TEE,0x1c3f58,0x9c9a94,0x122534,SOLID,0,1,26}},
        {{0,4,1.08f,.05f,CLAP_CLOSED,HOODIE,0x434b5a,0x858b95,0x20242b,SOLID,0,0,27}},
        {{1,4,.97f,.05f,FLAG,LONGTEE,0x18202f,0x5f2023,0x9c9a94,SOLID,1,8,28}},
        {{1,4,.95f,.06f,FOLDED,SHIRT,0xe6e4e0,0x9db4c9,0x3a4d63,SOLID,0,1,29}},
        {{1,4,.99f,.04f,LAP,LONGTEE,0x4a1622,0x7d6a5a,0x2a0b13,RAGLAN,0,4,30}},
        {{0,2,1.03f,.05f,LAP,SHIRT,0xeeece6,0xe2dfd6,0xc9c5ba,SOLID,0,1,31},THOBE},
        {{0,3,1.00f,.06f,FOLDED,SHIRT,0xeeece6,0xe2dfd6,0xc9c5ba,SOLID,0,1,32},THOBE},
        {{0,2,.98f,.07f,FILM,SHIRT,0xeeece6,0xe2dfd6,0xc9c5ba,SOLID,0,1,33},THOBE},
        {{1,2,.99f,.05f,FOLDED,LONGTEE,0x15161a,0x2a2b30,0x15161a,SOLID,0,8,34},ABAYA}};
    return v;
}
const std::vector<Head>& heads(){
    static const std::vector<Head> v{   // columns as in crowd_head.h
        {{0,0,1.00f,1.02f,1.02f,1.06f,.98f,.86f,1.10f,.96f,.98f,.02f,.15f,0,PARTED,0x4b3422,0,BARE,0,0,1,NOTHING,.35f,1}},
        {{0,0,1.03f,1.08f,.98f,.96f,1.08f,.82f,1.00f,1.02f,.92f,-.03f,.45f,.35f,BALDING,0x8d857b,0,BARE,0,0,0,GLASSES,.95f,2}},
        {{0,0,.98f,.96f,1.04f,1.00f,.94f,.92f,.95f,.98f,1.02f,.03f,.10f,0,CROP,0x6a4a2b,0,CAP,0x7a1c20,0xb9b5ac,3,NOTHING,.30f,3}},
        {{1,0,.99f,.93f,.95f,.90f,.90f,1.06f,.70f,1.04f,1.10f,.06f,.50f,.20f,LONG,0x7d5230,.165f,BARE,0,0,0,NOTHING,.10f,4}},
        {{1,0,.97f,.95f,.97f,.94f,.92f,.98f,.75f,1.00f,1.05f,.04f,.10f,0,PONY,0xa98350,.13f,CAP,0x24272d,0xb9bec4,0,NOTHING,.15f,5}},
        {{1,0,1.00f,.98f,.96f,.98f,.96f,.88f,.80f,.98f,1.00f,.00f,.30f,0,BOB,0x9b9690,.085f,BARE,0,0,0,GLASSES,.80f,6}},
        {{0,1,1.02f,1.00f,.99f,.90f,1.04f,1.00f,.85f,1.06f,.88f,.10f,.10f,0,SWEPT,0x15110f,0,BARE,0,0,0,GLASSES,.15f,7}},
        {{0,1,1.01f,1.05f,1.00f,.93f,1.08f,.96f,.92f,1.05f,.86f,.09f,.55f,.60f,CROP,0x14110f,0,BARE,0,0,1,DEFENDERS,.30f,8}},
        {{0,1,1.04f,1.03f,.98f,.92f,1.06f,.92f,.90f,1.04f,.85f,.08f,.20f,0,PARTED,0x6d6a68,0,BUCKET,0x3b4a3f,0xc9c5ba,0,NOTHING,.85f,9}},
        {{1,1,1.00f,.92f,.94f,.86f,.98f,1.08f,.68f,1.06f,.95f,.12f,.35f,0,LONG,0x17120f,.175f,BARE,0,0,0,NOTHING,.05f,10}},
        {{1,1,1.02f,.94f,.93f,.85f,1.00f,1.02f,.70f,1.08f,.92f,.11f,.55f,.55f,BUN,0x1c1512,0,BARE,0,0,0,GLASSES,.10f,11}},
        {{1,1,1.01f,.96f,.95f,.88f,1.02f,.98f,.72f,1.04f,.90f,.09f,.15f,0,BOB,0x221814,.070f,CAP,0xe9e6de,0x27406d,0,NOTHING,.35f,12}},
        {{0,2,1.00f,1.03f,1.00f,1.02f,1.14f,1.10f,1.05f,1.02f,.96f,.03f,.20f,0,CROP,0x12100f,0,BARE,0,0,2,NOTHING,.40f,13}},
        {{0,2,1.02f,1.06f,.97f,.97f,1.16f,1.06f,.98f,1.05f,.92f,.05f,.50f,.45f,SWEPT,0x15110f,0,CAP,0x1b1d22,0x5a5d62,0,NOTHING,.25f,14}},
        {{1,2,.99f,.94f,.95f,.93f,1.06f,1.14f,.75f,1.05f,1.04f,.06f,.40f,.15f,SCARF,0x15110f,0,BARE,0x1d2f36,0x77807f,0,NOTHING,.20f,15}},
        {{1,2,1.00f,.96f,.96f,.92f,1.05f,1.12f,.74f,1.04f,1.03f,.07f,.15f,0,LONG,0x1b1310,.150f,BARE,0,0,0,DEFENDERS,.15f,16}},
        {{1,2,1.01f,.97f,.94f,.95f,1.08f,1.10f,.76f,1.06f,1.00f,.05f,.30f,0,SCARF,0x15110f,0,BARE,0x6e6068,0x4a3a47,0,GLASSES,.50f,17}},
        {{0,3,.98f,1.00f,1.05f,1.10f,1.08f,1.08f,1.12f,.98f,1.02f,.00f,.20f,0,PARTED,0x120f0e,0,BARE,0,0,3,NOTHING,.35f,18}},
        {{0,3,1.00f,1.02f,1.02f,1.06f,1.10f,1.04f,1.06f,1.00f,1.00f,.01f,.50f,.50f,SHAVED,0x141110,0,BARE,0,0,1,GLASSES,.45f,19}},
        {{1,3,.98f,.92f,1.00f,1.02f,1.00f,1.14f,.80f,1.02f,1.10f,.05f,.45f,.25f,PONY,0x16110f,.17f,BARE,0xc8352e,0,0,NOTHING,.15f,20}},
        {{1,3,.99f,.95f,.98f,.98f,1.02f,1.10f,.78f,1.02f,1.06f,.04f,.10f,0,LONG,0x1d1512,.180f,BARE,0,0,0,GLASSES,.40f,21}},
        {{0,4,1.01f,1.05f,1.00f,.98f,1.26f,1.24f,1.04f,1.04f,.98f,.03f,.45f,.40f,SHAVED,0x0d0b0a,0,BARE,0,0,2,NOTHING,.25f,22}},
        {{0,4,1.00f,1.02f,1.03f,1.02f,1.22f,1.20f,1.00f,1.02f,1.00f,.02f,.10f,0,CURLS,0x100d0c,0,BARE,0,0,1,NOTHING,.20f,23}},
        {{0,4,1.02f,1.08f,.98f,1.00f,1.28f,1.18f,1.06f,1.05f,.96f,.02f,.25f,0,CROP,0x55504d,0,CAP,0x1a2438,0x9c9a94,3,NOTHING,.70f,24}},
        {{1,4,.99f,.94f,.97f,.94f,1.18f,1.26f,.76f,1.05f,1.08f,.06f,.55f,.50f,CURLS,0x14100e,0,BARE,0,0,0,NOTHING,.10f,25}},
        {{1,4,1.00f,.96f,.99f,.96f,1.16f,1.22f,.78f,1.04f,1.05f,.05f,.15f,0,BUN,0x120e0d,0,BARE,0,0,0,DEFENDERS,.25f,26}},
        {{0,2,1.00f,1.02f,1.01f,1.05f,1.08f,1.02f,1.10f,1.00f,.98f,.03f,.20f,0,SCARF,0x14110f,0,BARE,0xf1efea,0xe4e1d9,2,NOTHING,.40f,31},THOBE},
        {{0,2,1.02f,1.05f,.99f,1.02f,1.10f,1.00f,1.06f,1.02f,.95f,.04f,.10f,0,SCARF,0x14110f,0,BARE,0xeeebe4,0xb23a35,3,GLASSES,.55f,32},THOBE},
        {{0,3,.99f,1.01f,1.03f,1.08f,1.08f,1.06f,1.08f,.98f,1.00f,.02f,.35f,.2f,SCARF,0x120f0e,0,BARE,0xf1efea,0xe4e1d9,1,NOTHING,.30f,33},THOBE},
        {{1,2,1.00f,.95f,.96f,.94f,1.05f,1.12f,.76f,1.05f,1.05f,.06f,.25f,0,SCARF,0x15110f,0,BARE,0x17181c,0x2b2c32,0,NOTHING,.25f,34},ABAYA}};
    return v;
}
int L(){return int(legs().size());}
int U(){return int(tops().size());}
int H(){return int(heads().size());}

// Plain team colours by eye, in the order pitSpots uses for `team`.
struct Kit{unsigned suit,panel,trim,shell,band;};       // overalls, chest panel, piping, helmet, helmet stripe
constexpr int TEAMS=10;
const Kit KIT[TEAMS]={
    {0xd9dcdd,0x24282b,0x12a89a,0xc9ced1,0x12a89a},     // 0 silver and teal
    {0xb3161b,0xb3161b,0xf0ede6,0xb3161b,0xf0ede6},     // 1 red
    {0x18233f,0x18233f,0xc8282c,0x18233f,0xe3b321},     // 2 navy
    {0xe58fb4,0xf0ede6,0x2b4f9e,0xe58fb4,0xf0ede6},     // 3 pink
    {0xf0efeb,0x16305c,0xc8282c,0xf0efeb,0x16305c},     // 4 white and navy
    {0x17181a,0xf0c915,0xf0c915,0xf0c915,0x17181a},     // 5 black and yellow
    {0x1f3f95,0x1f3f95,0xc8282c,0x1f3f95,0xc8282c},     // 6 blue and red
    {0x3b3e42,0x17181a,0xc8282c,0x8d9296,0xc8282c},     // 7 greys and red
    {0xe8741a,0x1b1c1e,0x1b1c1e,0xe8741a,0x1b1c1e},     // 8 orange and black
    {0xf0efeb,0xa3202b,0xa3202b,0xa3202b,0xf0efeb}};    // 9 white and dark red
const Kit MARSHAL{0x234a94,0xefece4,0xe9762b,0,0},FIRE{0x202328,0x202328,0xd8dc2a,0xd6dd22,0x202328},
    WHITE{0xe2e4e6,0xc9cdd2,0xe2e4e6,0,0},HIVIS{0xc6de1c,0x22262b,0xb9bdc0,0,0},
    POST{0x1b2130,0x1b2130,0xcfcf5a,0xe6dc22,0},         // shell = his cap
    STOOPER{0x3c4474,0x1b2130,0x1b2130,0,0};             // blue back, dark sleeves and trousers
enum Suit{MARSHALS=TEAMS,FIREMEN,WHITES,YELLOWS,POSTMAN,LOOKER,SUITS};     // after the teams; WHITES is a plain white shirt, YELLOWS a hi-vis jacket, POSTMAN the marshal at the start line, LOOKER the person bent over the barrier at s 243.5
enum Part{SUIT_LEGS,SUIT_FOLDED,SUIT_READY,SUIT_HELMET,TEAM_SHIRT,SUIT_BENT,SUIT_PHOTO,PARTS};
const Kit& kit(int suit){return suit<TEAMS?KIT[suit]:suit==MARSHALS?MARSHAL:suit==FIREMEN?FIRE:suit==WHITES?WHITE:suit==YELLOWS?HIVIS:suit==POSTMAN?POST:STOOPER;}
UpperSpec suitTop(int suit,int part){
    const Kit& k=kit(suit);const int tone=(suit*7+part*3)%5;const unsigned seed=400+suit*8+part;
    if(suit==POSTMAN)return {0,2,1.05f,.05f,FOLDED,JACKET,k.suit,k.panel,k.suit,SOLID,0,0,seed};       // the band is laid on in buildPostman
    if(suit==LOOKER)return {0,2,1.02f,.62f,CLASPED,JACKET,k.suit,k.panel,k.trim,RAGLAN,0,0,seed};
    if(part==SUIT_BENT)return {0,tone,1.02f,.62f,CLASPED,suit==WHITES?SHIRT:JACKET,k.suit,k.panel,k.trim,suit==WHITES||k.panel==k.suit?SOLID:PANELS,0,0,seed};
    if(suit==WHITES)return {0,tone,1.02f,.05f,part==SUIT_PHOTO?FILM:part==SUIT_FOLDED?FOLDED:LAP,part==TEAM_SHIRT?POLO:SHIRT,k.suit,k.panel,k.trim,SOLID,part==TEAM_SHIRT,1,seed};
    if(part==TEAM_SHIRT)return {0,tone,1.02f,.10f,suit%2?SCROLL:LAP,POLO,k.suit,k.trim,k.panel,YOKE,1,1,seed};
    return {0,tone,1.02f,.05f,part==SUIT_FOLDED?FOLDED:LAP,JACKET,k.suit,k.panel,k.trim,k.panel==k.suit?YOKE:PANELS,suit==TEAMS,0,seed};
}
int base(){return L()+U()+H();}
int suitModel(int suit,int part){return base()+suit*PARTS+part;}

// The crew at the pit wall in frames 383 to 446: clothes and build of each one, in the order of LEAN below. Their hands meet the pit boards of
// bh_sign.cpp: two palms either side of a board's edge or handle, one fist for the board held overhead.
enum Crew{SLIM,BIG,CAPPED,GREY,DARK,BACK,PANEL,LILAC,RAISED,REDCAP,PALE,CREW};
const UpperSpec CREWTOP[CREW]={
    {0,1,.96f,.08f,CLAP_CLOSED,LONGTEE,0xd3d9e2,0x2f55a4,0x2f55a4,RAGLAN,0,1,801},
    {0,0,1.17f,.12f,CLAP_CLOSED,LONGTEE,0x15171b,0x15171b,0xd8641e,SOLID,0,1,802},      // orange neckband, laid on in buildCrew
    {0,2,1.02f,.62f,CLASPED,LONGTEE,0x181b22,0x2747a0,0x2747a0,RAGLAN,0,1,803},
    {0,0,1.04f,.10f,CLAP_CLOSED,JACKET,0x1c2029,0x4c5360,0x1c2029,YOKE,0,1,804},
    {0,3,1.00f,.62f,CLASPED,SHIRT,0x17191e,0x17191e,0x17191e,SOLID,0,1,805},
    {0,2,.98f,.05f,FOLDED,LONGTEE,0x1d2026,0x1d2026,0x1d2026,SOLID,0,0,806},
    {0,1,1.00f,.10f,CLAP_CLOSED,POLO,0xb9bec6,0x8d1d22,0x8d1d22,YOKE,0,1,807},
    {0,3,.97f,.62f,CLASPED,SHIRT,0x8f86ab,0x8f86ab,0x8f86ab,SOLID,0,4,808},
    {0,4,1.00f,.04f,FIST_UP,LONGTEE,0x1b1f2b,0x1b1f2b,0x1b1f2b,SOLID,0,0,809},
    {0,0,1.02f,.05f,FOLDED,POLO,0xa81f24,0xa81f24,0xa81f24,SOLID,0,1,810},
    {0,2,.99f,.06f,LAP,SHIRT,0xc4c3bd,0xc4c3bd,0xc4c3bd,SOLID,0,1,811}};
const HeadSpec CAPHEAD{0,2,1.01f,1.03f,1.00f,1.01f,1.10f,1.05f,1.00f,1.02f,.95f,.04f,.25f,.15f,CROP,0x15110f,0,CAP,0xe3e6ea,0xb3262b,0,NOTHING,.35f,51};
int crewModel(int who){return base()+SUITS*PARTS+who;}             // the last one is the head with the cap

// ---- Local dress. A long robe is one cloth hung over both legs: the outside of two bent sheets, hip to knee and knee to hem.
float toTriangle(V p,V a,V b,V c){
    V ab=b-a,bc=c-b,ca=a-c,pa=p-a,pb=p-b,pc=p-c,n=cross(ab,ca);
    auto sg=[](float x){return x<0?-1.f:1.f;};
    auto edge=[](V q,V e){V d=q-e*std::clamp(dot(q,e)/std::max(dot(e,e),1e-10f),0.f,1.f);return dot(d,d);};
    if(sg(dot(cross(ab,n),pa))+sg(dot(cross(bc,n),pb))+sg(dot(cross(ca,n),pc))<2.f)return std::sqrt(std::min({edge(pa,ab),edge(pb,bc),edge(pc,ca)}));
    return std::abs(dot(n,pa))/std::max(len(n),1e-9f);
}
Scene buildRobe(const LegSpec& a){
    Scene s=buildLegs(a);                               // trousers and shoes under the hem
    const float floor=a.stand?0.f:-CROWD_PAN,thigh=.415f,shin=.405f;const V base{0,0,a.stand?STAND_LIFT:0.f};
    V hip[2],knee[2],foot[2];
    for(int i=0;i<2;i++){                               // the same joints as buildLegs
        float sd=i?1.f:-1.f;hip[i]=base+V{0,sd*.088f,.098f};
        if(a.stand){foot[i]={a.fore[i],sd*(.088f+a.side[i]),floor+.092f};knee[i]=bend(hip[i],foot[i],thigh,shin,V{1,sd*.25f,0});}
        else{
            knee[i]={thigh*std::cos(a.splay[i]),sd*(.088f+thigh*std::sin(a.splay[i])),0};
            foot[i]={knee[i].x+a.fore[i],knee[i].y+sd*a.side[i],floor+.092f};
            knee[i].z=foot[i].z+std::sqrt(std::max(.02f,shin*shin-a.fore[i]*a.fore[i]-a.side[i]*a.side[i]));
        }
    }
    const float hem=floor+.082f;
    auto sheet=[](V p,V a,V b,V c,V d){return std::min(toTriangle(p,a,b,c),toTriangle(p,a,c,d));};
    auto robe=[&](V p){
        const float mid=1-std::min(1.f,(p.y/.13f)*(p.y/.13f)),down=ease01(knee[0].z,hem,p.z);
        const float up=sheet(p,hip[0],hip[1],knee[1],knee[0]),low=sheet(p,knee[0],knee[1],foot[1],foot[0]);
        float d=smin(up-.092f*std::sqrt(a.build)+.016f*mid,low-(a.stand?.088f:.082f)-.014f*down+.014f*mid,.035f);
        // Folds hang from the knees and fan out towards the hem; across the lap they run from side to side.
        d-=.0085f*(crease(p,{0,1,.10f},.058f,.30f,a.seed+90)-.42f)*(.25f+.75f*down);
        d-=.0050f*(crease(p,{1,.2f,0},.050f,.14f,a.seed+91)-.42f)*(1-down);
        if(!a.stand)d=smax(d,std::min(.0020f-p.z-1.2f*std::max(0.f,p.x-.20f),p.z+.055f),.012f);      // flat on the pan
        d=smax(d,-std::max(low-.070f,p.z-hem-.045f),.003f);                                        // open at the bottom
        return smax(smax(d,hem-p.z,.003f),p.z-base.z-.200f,.006f)*.92f;
    };
    V lo{-.14f,-.22f,hem-.01f},hi{.16f,.22f,base.z+.21f};
    for(int i=0;i<2;i++)for(V p:{knee[i],foot[i]})for(int c=0;c<2;c++){lo[c]=std::min(lo[c],p[c]-.125f);hi[c]=std::max(hi[c],p[c]+.125f);}
    int cloth[3];for(int i=0;i<3;i++)cloth[i]=s.mat(rgb(a.col)*(.96f+.03f*i),.72f,0,FABRIC);
    lay(s,solid(robe,axis(lo.x,hi.x,.0060f),axis(lo.y,hi.y,.0060f),axis(lo.z,hi.z,.0060f),.0025f),
        [&](V p){return cloth[std::clamp(int(1.5f+1.4f*noise(p*14.f,a.seed+92)),0,2)];});
    return s;
}
// Double black cord that holds a man's headcloth.
Scene buildCorded(const HeadSpec& h){
    Scene s=buildHead(h);const Skull f(h);const float sc=headScale(h.sex);
    int cord=s.mat(rgb(0x0d0d0f),.62f,0,FABRIC);
    for(int k=0;k<2;k++){
        std::vector<V> l,n;
        for(int j=0;j<72;j++){
            float a=TAU*j/72;V p{-.004f+.105f*std::cos(a),.085f*std::sin(a),0};
            for(int it=0;it<8;it++){
                p.z=.090f+.013f*k+.16f*p.x;V d{p.x+.004f,p.y,0};
                p-=unit(d)*(.9f*(f.core(p)-.0165f));
            }
            p.z=.090f+.013f*k+.16f*p.x;l.push_back((p-V{NECK_X,0,NECK_Z})*sc);n.push_back({0,0,1});
        }
        sweep(s,l,n,.0068f,.0066f,cord,12,true);
    }
    return s;
}
// Closed crew helmet over a balaclava. The visor is dark, so there is no face behind it.
Scene buildHelmet(const Kit& k,unsigned seed){
    Scene s;const V neck{NECK_X,0,NECK_Z};
    auto lift=[&](Mesh m){for(auto& v:m.v)v.p=v.p-neck;return m;};auto in=[&](V p){return p+neck;};
    int shell=s.mat(rgb(k.shell),.22f,0,PAINT,.8f),band=s.mat(rgb(k.band),.24f,0,PAINT,.8f),visor=s.mat({.010f,.011f,.014f},.05f,0,PLAIN,1),
        seal=s.mat(rgb(0x101113),.6f,0,RUBBER),knit=s.mat(rgb(0x202226),.85f,0,FABRIC),steel=s.mat(rgb(0x8c9095),.3f,.9f,STEEL);
    auto port=[](V q){                                  // below 0 inside the eye opening
        float side=std::abs(q.y);return std::max(std::abs(q.z-.026f-.10f*side)-.041f+.10f*side,.012f-q.x);};
    auto outer=[&](V q){
        float d=smin(ball(q,{-.006f,0,.050f},{.138f,.119f,.127f}),ball(q,{.046f,0,-.032f},{.102f,.093f,.086f}),.055f);
        d=smin(d,ball(q,{-.045f,0,-.020f},{.090f,.100f,.090f}),.045f);
        d=smax(d,-.098f+.16f*q.x-q.z,.012f);
        float e=port(q);
        if(q.x>0){d+=groove(e,.0020f,.0022f);d-=.0022f*ease01(.001f,-.004f,e);}
        d+=groove(std::max(std::abs(std::abs(q.y)-.026f)-.012f,std::abs(q.z+.058f+.10f*(q.x-.13f))-.0025f),.0016f,.0030f)*(q.x>.08f?1.f:0.f);
        return smax(d,-limb(q,{-.030f,0,-.200f},{-.020f,0,-.075f},.082f,.078f),.006f);
    };
    std::vector<Paint> paint{
        {[&](V p){V q=in(p);return std::max(std::abs(q.y)-.026f,.02f-q.z);},band},
        {[&](V p){V q=in(p);return std::max(std::abs(q.z+.075f)-.006f,q.x-.09f);},band},
        {[&](V p){V q=in(p);return q.x>0?port(q)-.0035f:.05f;},seal},
        {[&](V p){V q=in(p);return q.x>0?port(q):.05f;},visor}};
    lay(s,lift(solid(outer,axis(-.160f,.165f,.0036f),axis(-.135f,.135f,.0036f),axis(-.135f,.190f,.0036f),.0009f)),flat(shell),paint);
    auto cowl=[&](V q){float d=limb(q,{-.028f,0,-.060f},{-.036f,0,-.172f},.0640f,.0700f);
        return smax(d-.0030f*(crease(q,{.2f,0,1},.017f,.07f,seed)-.42f),-.186f-q.z,.006f);};
    lay(s,lift(solid(cowl,axis(-.125f,.060f,.0045f),axis(-.092f,.092f,.0045f),axis(-.200f,.020f,.0045f))),flat(knit));
    for(float e:{-1.f,1.f}){V d{0,e,0},c=press(outer,{.020f,.125f*e,.026f},0,10)-neck;s.cyl(c-d*.002f,c+d*.0055f,.0135f,seal,40);s.cyl(c+d*.0055f,c+d*.0070f,.0060f,steel,28);}
    return s;
}
// The start-line marshal, read off the clip at frames 306 and 333: yellow cap, dark top, and a pale yellow band .61 m below the top of the
// cap, just clear of the black bar on the post in front of him. Bar, band and cap put the cap 1.88 m up, so he is a tall man.
constexpr float TALL=1.10f;
Scene buildPostman(int part){
    const Kit& k=kit(POSTMAN);
    Scene s=part==SUIT_LEGS?buildLegs(leg(1,CHINOS,k.suit,-1,0x18191b,0x222224,0x202226,1.05f,400u+POSTMAN)):
        part==SUIT_HELMET?buildHead({0,2,1.01f,1.04f,.98f,1.00f,1.10f,1.04f,1.02f,1.03f,.94f,.04f,.35f,.30f,CROP,0x15110f,0,CAP,k.shell,k.shell,0,NOTHING,.45f,41}):
        buildUpper(suitTop(POSTMAN,part));
    for(auto& t:s.tris)for(Vert* v:{&t.a,&t.b,&t.c})v->p=v->p*TALL;
    if(part==SUIT_LEGS||part==SUIT_HELMET)return s;
    const int band=s.mat(rgb(k.trim),.45f,0,FABRIC);
    for(auto& t:s.tris)if(s.mats[t.mat].finish==FABRIC&&std::abs((t.a.p.z+t.b.p.z+t.c.p.z)/3-(1.27f-STAND_LIFT*TALL))<.032f)t.mat=band;
    return s;
}
// A jacket's cuffs are painted by distance from the wrist, which also marks the chest and the other sleeve when the arms are folded. Here
// that cloth gets back the colour its pattern gives it. Materials 5, 6 and 7 of buildUpper are the garment's three colours.
Scene tidyCuffs(Scene s,const UpperSpec& a){
    if(a.cut!=JACKET||a.pose!=FOLDED)return s;
    const Upper u(a);
    for(auto& t:s.tris){
        if(s.mats[t.mat].finish==SKIN)break;            // the garment comes first
        if(t.mat!=7)continue;
        const V p=(t.a.p+t.b.p+t.c.p)/3.f;const auto arm=u.downArm(p);bool near=false,cuff=false;
        for(int i=0;i<2;i++){
            const V f=unit(u.H[i]-u.E[i]),d=p-u.H[i];const float along=dot(d,f);
            if(len(d)>.121f||along<-.049f)continue;
            near=true;cuff|=arm.i==i&&len(d-f*along)<.052f;
        }
        if(!near||cuff)continue;
        const V q=u.local(p);const bool sleeve=u.onSleeve(p,arm)<0;
        const float side=std::abs(q.y)-.112f-.10f*std::max(0.f,q.z-.10f);
        if(a.pattern==PANELS&&!sleeve)t.mat=side>0?6:side>-.0068f?7:5;
        else if(a.pattern!=YOKE||std::abs(.184f+.05f*std::abs(p.y)-q.z)>.0045f)t.mat=5;
    }
    return s;
}
Scene buildCrew(int who){
    if(who==CREW)return buildHead(CAPHEAD);
    Scene s=buildUpper(CREWTOP[who]);if(who!=BIG)return s;
    const Upper u(CREWTOP[who]);
    for(auto& t:s.tris){if(s.mats[t.mat].finish==SKIN)break;if(u.opening((t.a.p+t.b.p+t.c.p)/3.f)<.0165f)t.mat=7;}
    return s;
}
Scene parts(int k){
    if(k<L()){auto& l=legs()[k];return l.dress==USUAL?buildLegs(l.s):buildRobe(l.s);}
    k-=L();if(k<U())return buildUpper(tops()[k].s);
    k-=U();if(k<H()){auto& h=heads()[k];return h.dress==THOBE?buildCorded(h.s):buildHead(h.s);}
    k-=H();if(k>=SUITS*PARTS)return buildCrew(k-SUITS*PARTS);
    const int suit=k/PARTS,part=k%PARTS;
    if(suit==POSTMAN)return buildPostman(part);
    if(part==SUIT_LEGS)return buildLegs(leg(1,CHINOS,suit==LOOKER?kit(suit).panel:kit(suit).suit,-1,0x18191b,0x222224,0x202226,1.05f,400u+suit));
    if(part==SUIT_HELMET)return buildHelmet(kit(suit),400u+suit);
    return tidyCuffs(buildUpper(suitTop(suit,part)),suitTop(suit,part));
}
// The shared skin colours are brighter and redder than measured skin, which shows when thousands of faces and arms add up. They are muted
// past real skin on purpose, since faces this small show little warmth in the broadcast picture. Much more than this looks lifeless up close.
Scene build(int k){
    Scene s=parts(k);
    // Clothes in the clip lean blue: against the white band under the stand, its whites measure 14 % bluer and its darks more. Team kit keeps its colours.
    for(auto& m:s.mats){
        const float l=.2126f*m.color.x+.7152f*m.color.y+.0722f*m.color.z;
        if(m.finish==SKIN)m.color=mix(m.color,V{l,l,l},.60f)*(1-.22f*ease01(.08f,.40f,l));
        else if(k<base())m.color=m.color*mix(V{.82f,.99f,1.20f},V{.87f,.90f,1.06f},ease01(.35f,.75f,l));
    }
    return s;
}

// ---- Who is where ----
// People on the pit wall walkway, read off the clip at frames 20, 167, 212, 242, 254, 293 and 305 with the solved camera: about 0.3 m
// across and 1 m along. Clothes are the nearest plain colour. Whoever crouches in the clip bends over here. Nobody is listed where
// the clip does not show the walkway clearly, and some moved up to 2 m to stay clear of a team stand or equipment.
// GONE keeps the place of someone taken off the list, so that everybody after them stays the same person.
// Walkway floor .10; the lane beyond y = -12.2 and the strip on the track side of the wall are at road level.
struct Waller{float s,y,face;int suit,part;};           // face: degrees, 90 = towards the track
constexpr float STOOP=.52f,LOOK=.12f;                   // extra bend at the hips of someone working low down, and of the one at the barrier
constexpr int GONE=-1;
const Waller WALL[]={
    {9.3f,-11.65f,95,WHITES,TEAM_SHIRT},{57.5f,-10.7f,80,6,SUIT_READY},{63.9f,-10.9f,70,WHITES,SUIT_FOLDED},{71.4f,-10.4f,100,WHITES,SUIT_READY},
    {75.2f,-10.3f,90,MARSHALS,SUIT_READY},{77.4f,-11.0f,110,6,SUIT_FOLDED},{80.6f,-11.6f,60,6,SUIT_READY},{82.9f,-11.6f,120,WHITES,SUIT_FOLDED},
    {83.2f,-10.6f,85,4,TEAM_SHIRT},{85.6f,-11.1f,75,MARSHALS,SUIT_FOLDED},{97.1f,-11.25f,95,FIREMEN,SUIT_READY},{99.95f,-10.6f,75,6,SUIT_BENT},
    {102.7f,-11.6f,130,1,SUIT_FOLDED},{104.75f,-11.5f,60,WHITES,TEAM_SHIRT},{112.6f,-11.6f,90,1,SUIT_READY},
    {121.8f,-12.02f,95,WHITES,SUIT_PHOTO},{122.7f,-12.6f,80,WHITES,SUIT_PHOTO},{123.2f,-10.7f,90,1,SUIT_READY},{124.4f,-10.35f,80,4,TEAM_SHIRT},
    {128.8f,-11.6f,60,WHITES,SUIT_FOLDED},{129.6f,-11.6f,135,9,TEAM_SHIRT},{133.0f,-11.6f,90,WHITES,TEAM_SHIRT},{141.1f,-10.95f,120,2,SUIT_FOLDED},
    {145.4f,-10.6f,90,1,SUIT_BENT},{149.0f,-10.85f,85,2,SUIT_BENT},{150.5f,-10.85f,100,6,SUIT_BENT},{153.9f,-10.8f,90,FIREMEN,SUIT_READY},
    {155.0f,-10.6f,90,6,SUIT_BENT},{158.3f,-10.6f,85,WHITES,SUIT_BENT},{160.4f,-10.5f,90,MARSHALS,SUIT_READY},
    {190.0f,-10.6f,80,2,SUIT_BENT},{191.5f,-10.98f,110,2,SUIT_FOLDED},{192.8f,-10.6f,75,YELLOWS,SUIT_READY},{193.5f,-10.35f,95,WHITES,TEAM_SHIRT},
    {194.6f,-10.3f,85,WHITES,SUIT_READY},{191.75f,-11.65f,20,1,SUIT_READY},{192.5f,-11.55f,170,9,TEAM_SHIRT},{193.3f,-11.6f,185,WHITES,SUIT_FOLDED},
    {195.5f,-10.7f,60,2,SUIT_BENT},{199.4f,-12.02f,90,WHITES,TEAM_SHIRT},{200.1f,-12.02f,110,2,SUIT_READY},
    {197.7f,-9.05f,110,GONE,SUIT_BENT},{198.4f,-9.3f,75,GONE,SUIT_BENT},{204.4f,-9.2f,95,GONE,SUIT_BENT},      // the clip has the backs of two pit boards here
    {209.1f,-10.9f,90,MARSHALS,SUIT_FOLDED},{216.5f,-10.6f,70,2,SUIT_READY},{216.7f,-11.4f,100,WHITES,TEAM_SHIRT},{217.7f,-10.98f,90,6,SUIT_BENT},
    {219.2f,-11.5f,80,WHITES,SUIT_FOLDED},{220.8f,-11.45f,95,4,TEAM_SHIRT},{223.0f,-11.0f,110,WHITES,SUIT_READY},{223.6f,-11.6f,90,2,SUIT_FOLDED},
    {225.3f,-11.2f,75,9,TEAM_SHIRT},{228.1f,-11.1f,90,WHITES,SUIT_FOLDED},{231.9f,-11.0f,100,WHITES,TEAM_SHIRT},{236.1f,-11.05f,85,2,SUIT_FOLDED},
    {250.2f,-10.9f,90,YELLOWS,SUIT_READY},
    {-4.4f,14.52f,-90,POSTMAN,SUIT_FOLDED},             // behind the marshal post on the driver's left
    {243.5f,13.85f,90,LOOKER,SUIT_BENT}};                // bent over the barrier on the driver's left, frame 446. Add new people at the end: everyone is numbered by place
// The crew leaning out through the openings of the pit wall's fence, in the order of Crew. They stand on the step along the wall, whose top is
// .95 below the wall's. MOVE shifts all of them along the wall together with the openings, the step and the boards.
struct Leaner{float s,y,face;int leg;bool step;float stoop,size;};
constexpr float MOVE=0,STEP_DOWN=.95f;
const Leaner LEAN[CREW]={
    {184.0f,-10.275f,90,11,true,.10f,1.00f},{204.3f,-10.27f,90,11,true,.20f,1.03f},{235.1f,-10.31f,97,12,true,.06f,1.00f},
    {262.0f,-10.275f,90,13,true,.20f,1.00f},{270.0f,-10.31f,82,12,true,.04f,1.00f},{287.0f,-10.45f,88,11,true,0,1.00f},
    {312.0f,-10.23f,90,14,true,.12f,1.00f},{318.2f,-10.31f,101,10,true,.05f,1.00f},{322.63f,-10.30f,90,12,true,0,1.03f},
    {344.9f,-10.55f,95,11,false,0,1.00f},{347.6f,-10.45f,86,13,false,.10f,1.00f}};
struct Person{V pos;float yaw,turned;int leg,top,head;uint32_t id;float follow,lag,smooth,still;bool stand;UpperSpec u;V neck;float swing,stoop,size=1;};
struct Cast{
    std::vector<Person> all;size_t seats=0,pit=0,wall=0;
    struct Seated{V pos;int leg,top,head;bool up;};
    static constexpr float PATCH=4;
    std::unordered_map<int64_t,std::vector<Seated>> ground;
    static int64_t patch(int x,int y){return (int64_t(x)<<32)^int64_t(uint32_t(y));}
    void finish(Person& q,Rng& r){
        const Upper up(q.u);q.neck=up.neck;q.swing=up.swing();
        q.follow=q.u.pose==SCROLL||r.u()<.12f?0.f:r.in(.55f,.97f);
        q.lag=r.in(.10f,.62f);q.smooth=r.in(.16f,.60f);q.still=r.in(.35f,1.25f);all.push_back(q);
    }
    // One member of the public. mustStand = there is no seat here.
    void guest(V at,float yaw,uint32_t id,bool mustStand,bool pinned){
        Rng r(id^0x2b7eu);std::vector<float> nearL(L(),6.f),nearU(U(),6.f),nearH(H(),6.f);std::vector<const Seated*> around;
        bool raisedBeside=false,upBeside=false;
        const int px=int(std::floor(at.x/PATCH)),py=int(std::floor(at.y/PATCH));
        for(int a=-1;a<=1;a++)for(int b=-1;b<=1;b++){
            auto it=ground.find(patch(px+a,py+b));if(it==ground.end())continue;
            for(auto& q:it->second){
                const float d=len(q.pos-at);if(d>=PATCH)continue;
                around.push_back(&q);
                if(d<.75f&&std::abs(q.pos.z-at.z)<.30f){raisedBeside|=armsUp(tops()[q.top].s.pose);upBeside|=q.up;}
                nearL[q.leg]=std::min(nearL[q.leg],d);nearU[q.top]=std::min(nearU[q.top],d);nearH[q.head]=std::min(nearH[q.head],d);
            }
        }
        // Pick the look whose nearest double sits furthest away, with enough chance in it to avoid a pattern.
        auto choose=[&](const std::vector<float>& far,auto&& fits){
            int best=-1;float score=-1e9f;
            for(int i=0;i<int(far.size());i++){if(!fits(i))continue;float v=far[i]+1.4f*r.u();if(v>score){score=v;best=i;}}
            if(best<0)throw std::runtime_error("bh people: no matching part");
            return best;
        };
        const int top=choose(nearU,[&](int i){
            const int pose=tops()[i].s.pose;
            if(armsUp(pose)&&(raisedBeside||(upBeside&&!mustStand)))return false;       // raised arms need the air beside them
            return !mustStand||standPose(pose);});
        const Top& u=tops()[top];
        const bool risen=!mustStand&&!raisedBeside&&u.s.pose!=FOLDED&&standPose(u.s.pose)&&r.u()<RISEN,up=mustStand||risen;
        const int head=choose(nearH,[&](int i){auto& h=heads()[i];return h.dress==u.dress&&h.s.sex==u.s.sex&&h.s.tone==u.s.tone;});
        for(auto* q:around)if(q->top==top&&q->head==head)nearL[q->leg]=-9.f;            // never the same person twice in one view
        const int lg=choose(nearL,[&](int i){auto& l=legs()[i];return l.dress==u.dress&&(l.s.stand!=0)==up&&(l.s.tone<0||l.s.tone==u.s.tone);});
        ground[patch(px,py)].push_back({at,lg,top,head,up});
        Person q{};q.id=id;q.leg=lg;q.top=L()+top;q.head=L()+U()+head;q.u=u.s;q.stand=up;
        V f{std::cos(yaw),std::sin(yaw),0},side{-f.y,f.x,0};
        q.pos=at;if(!pinned)q.pos+=side*r.in(-.008f,.008f)+f*(risen?.235f:r.in(-.010f,.012f));
        if(risen)q.pos.z-=CROWD_PAN;
        q.turned=up?r.in(-.110f,.110f):r.in(-.030f,.030f);q.yaw=yaw+q.turned;finish(q,r);
    }
    void staff(const PitSpot& s,uint32_t id){
        Rng r(id^0x51c3u);Person q{};q.id=id;q.stand=!s.sit;q.pos=s.pos;q.turned=r.in(-.12f,.12f);q.yaw=s.yaw+q.turned;
        const int suit=s.role==PIT_MARSHAL?TEAMS:s.role==PIT_FIRE?TEAMS+1:std::clamp(s.team,0,TEAMS-1);
        // Seated staff and everyone on the pit wall wear a team shirt with ordinary dark trousers.
        const bool shirt=s.role==PIT_WALL,helmet=s.role==PIT_CREW||s.role==PIT_FIRE;
        const int part=shirt?TEAM_SHIRT:r.u()<.42f?SUIT_FOLDED:SUIT_READY;
        q.u=suitTop(suit,part);q.top=suitModel(suit,part);
        if(shirt||s.sit){std::vector<int> fit;for(int i=0;i<L();i++){auto& l=legs()[i];if(l.dress==USUAL&&l.s.tone<0&&(l.s.stand!=0)==!s.sit)fit.push_back(i);}q.leg=fit[r.pick(int(fit.size()))];}
        else q.leg=suitModel(suit,SUIT_LEGS);
        if(helmet)q.head=suitModel(suit,SUIT_HELMET);
        else{std::vector<int> fit;for(int i=0;i<H();i++){auto& h=heads()[i];if(h.dress==USUAL&&h.s.sex==0&&h.s.tone==q.u.tone)fit.push_back(i);}q.head=L()+U()+fit[r.pick(int(fit.size()))];}
        finish(q,r);
    }
    void leaner(int who,uint32_t id){
        const Leaner& w=LEAN[who];Rng r(id^0x5e1du);Person q{};q.id=id;q.stand=true;const float s=w.s+MOVE;
        q.pos={s,w.y,bh::ground(s,w.y)+(w.step?barrierFace(s,-1).top-STEP_DOWN:.10f)};q.turned=0;q.yaw=w.face*(PI/180);
        q.u=CREWTOP[who];q.top=crewModel(who);q.stoop=w.stoop;q.size=w.size;q.leg=w.leg;
        if(who==CAPPED)q.head=crewModel(CREW);
        else{const int pick[CREW]={7,0,-1,1,17,12,6,18,21,2,12};q.head=L()+U()+pick[who];}
        finish(q,r);
        auto& p=all.back();if(p.u.pose!=FOLDED&&p.u.pose!=LAP)p.swing=0;                // hands stay on the board or the wall
    }
    // One person on the pit wall walkway, from the list below.
    void waller(const Waller& w,uint32_t id){
        Rng r(id^0x3d5bu);Person q{};q.id=id;q.stand=true;q.pos={w.s,w.y,w.y>0?bh::ground(w.s,w.y):w.y<-12.2f?.003f:w.y>-9.65f?0.f:.10f};q.turned=r.in(-.10f,.10f);q.yaw=w.face*(PI/180)+q.turned;
        q.u=suitTop(w.suit,w.part);q.top=suitModel(w.suit,w.part);if(w.part==SUIT_BENT)q.stoop=w.suit==LOOKER?LOOK:STOOP;
        if(w.suit==POSTMAN)q.size=TALL;
        if(w.suit==WHITES||w.suit==YELLOWS||w.part==TEAM_SHIRT){std::vector<int> fit;for(int i=0;i<L();i++){auto& l=legs()[i];if(l.dress==USUAL&&l.s.tone<0&&l.s.stand)fit.push_back(i);}q.leg=fit[r.pick(int(fit.size()))];}
        else q.leg=suitModel(w.suit,SUIT_LEGS);
        if(w.suit==FIREMEN||w.suit==POSTMAN)q.head=suitModel(w.suit,SUIT_HELMET);
        else{std::vector<int> fit;for(int i=0;i<H();i++){auto& h=heads()[i];if(h.dress==USUAL&&h.s.sex==q.u.sex&&h.s.tone==q.u.tone)fit.push_back(i);}q.head=L()+U()+fit[r.pick(int(fit.size()))];}
        finish(q,r);
    }
    Cast(){
        std::vector<CrowdSeat> seat;standSeats(seat);seats=seat.size();
        for(auto& s:seat){
            if(!std::isfinite(s.pos.x+s.pos.y+s.pos.z+s.yaw))throw std::runtime_error("bh people: bad seat in block "+std::to_string(s.block));
            const uint32_t id=cellHash(s.block,s.row,s.col,0x7b1d);Rng r(id);
            // People come in parties of two to five next to each other, so seats fill and stay empty in short runs.
            const int shift=int(cellHash(s.block,s.row,0,0x33u)%5u),party=(s.col+4096+shift)/3;
            const float here=noise({s.col*.085f,s.row*.16f,s.block*3.7f},0x90u)+.5f*noise({s.col*.21f,s.row*.37f,s.block*1.3f},0x91u);
            const float taken=std::clamp(FULL+PATCHY*here,.40f,.985f),group=float(cellHash(s.block,s.row,party,0x34u)>>8)/16777216.f;
            if((r.u()<.55f?group:r.u())>=taken)continue;
            guest(s.pos,s.yaw,id,s.stand!=0,false);
        }
        std::vector<PitSpot> spot;pitSpots(spot);pit=spot.size();int n=0;
        for(auto& s:spot){
            if(!std::isfinite(s.pos.x+s.pos.y+s.pos.z+s.yaw))throw std::runtime_error("bh people: bad pit spot "+std::to_string(n));
            const uint32_t id=cellHash(n++,s.role,s.team,0x7b1e);
            if(s.role==PIT_GUEST)guest(s.pos,s.yaw,id,!s.sit,true);else staff(s,id);
        }
        n=0;for(auto& w:WALL){
            const uint32_t id=cellHash(n++,w.suit,w.part,0x7b1f);bool taken=w.suit==GONE;
            for(auto& s:spot)taken|=std::hypot(s.pos.x-w.s,s.pos.y-w.y)<.5f&&s.pos.z<2.f;       // whoever the pit builder put there stays
            if(!taken){waller(w,id);wall++;}
        }
        for(int i=0;i<CREW;i++){leaner(i,cellHash(i,0,0,0x7b20));wall++;}
    }
};
const Cast& cast(){static const Cast c;return c;}
struct Store{std::mutex m;std::unique_ptr<Scene> s;};
Store& store(int k){
    static const std::unique_ptr<Store[]> v(new Store[fanModels()]);
    if(k<0||k>=fanModels())throw std::out_of_range("bh fan model "+std::to_string(k));
    return v[k];
}
}

int fanModels(){return base()+SUITS*PARTS+CREW+1;}
const Scene& fanModel(int k){
    Store& q=store(k);std::lock_guard<std::mutex> hold(q.m);
    if(!q.s){q.s=std::make_unique<Scene>(build(k));q.s->tris.shrink_to_fit();}
    return *q.s;
}
void dropFanModel(int k){Store& q=store(k);std::lock_guard<std::mutex> hold(q.m);q.s.reset();}
void warmFanModels(const std::vector<Fan>& list,int threads){
    std::vector<char> want(fanModels());std::vector<int> todo;
    for(auto& f:list)if(!want.at(f.model)){want[f.model]=1;todo.push_back(f.model);}
    if(threads<=0)threads=std::max(1,int(std::thread::hardware_concurrency()));
    std::atomic<size_t> next{0};std::vector<std::thread> pool;std::exception_ptr fault;std::mutex m;
    for(int i=0;i<std::min(threads,int(todo.size()));i++)pool.emplace_back([&]{
        try{for(size_t k;(k=next++)<todo.size();)fanModel(todo[k]);}
        catch(...){std::lock_guard<std::mutex> hold(m);fault=std::current_exception();}
    });
    for(auto& t:pool)t.join();
    if(fault)std::rethrow_exception(fault);
}
std::vector<Fan> fans(double t,const std::function<V(double)>& car){
    const Cast& c=cast();
    constexpr int PAST=80;constexpr double STEP=.02;std::array<V,PAST+1> trail{};
    if(car)for(int i=0;i<=PAST;i++)trail[i]=car(t-STEP*i);
    auto seen=[&](double ago){double q=std::clamp(ago/STEP,0.,double(PAST));int i=std::min(int(q),PAST-1);return mix(trail[i],trail[i+1],float(q-i));};
    std::vector<Fan> out;out.reserve(c.all.size()*3);
    auto add=[&](int model,V p,double yaw,double pitch=0,double roll=0){out.push_back({model,Xform::rigid(p.x,p.y,p.z,yaw,pitch,roll)});};
    for(const Person& p:c.all){
        const float key=float(p.id%4096u);const int pose=p.u.pose;
        auto drift=[&](float rate,float lane){return noise({float(t)*rate+key*.731f,key*.317f+lane,lane*1.7f},p.id);};
        add(p.leg,p.pos,p.yaw);
        V seat=p.pos;if(p.stand)seat.z+=STAND_LIFT*p.size;
        // Follow the car: average over a personal window, soft limit at the shoulder, let go when it is far or behind.
        float look=0,down=0;const V eye=seat+V{0,0,.70f};
        if(car)for(int k=0;k<6;k++){
            V d=seen(p.lag+p.smooth*(k+.5)/6)-eye;float flatD=std::max(1.f,std::sqrt(d.x*d.x+d.y*d.y));
            float a=std::remainder(std::atan2(d.y,d.x)-p.yaw,TAU),keep=(1-ease01(140.f,260.f,flatD))*(1-ease01(2.0f,3.0f,std::abs(a)));
            look+=1.12f*std::tanh(a/1.12f)*keep/6;down+=std::atan2(d.z+.6f,flatD)*keep/6;
        }
        float glance=drift(.23f*p.still,1);                     // now and then towards a neighbour or a screen
        glance=(glance<0?-1.f:1.f)*ease01(.28f,.46f,std::abs(glance))*(.35f+.35f*float((p.id>>8)&255u)/255.f);
        look=look*p.follow+glance*(p.follow>0?.55f:1.f)+.22f*p.still*drift(.41f*p.still,2)+.05f*drift(1.3f,3);
        look=std::clamp(look,-1.20f,1.20f);
        float share=pose==FILM?.60f:pose==POINTING?.38f:lapPose(pose)?0.f:.20f;
        float body=std::clamp(look*share,-.42f,.42f)+(lapPose(pose)?.010f:.045f)*p.still*drift(.52f*p.still,4);
        body=std::clamp(body,-p.swing-p.turned,std::max(-p.swing-p.turned,p.swing-p.turned));  // arms stay off the neighbours; the head turns the rest
        if(pose==FILM)look=body+std::clamp(look-body,-.22f,.22f);
        float pitch=std::clamp(.75f*down*p.follow,-.42f,.10f)+.07f*drift(.33f*p.still,5)+(pose==SCROLL?-.50f+.30f*ease01(.1f,.4f,drift(.17f,7)):-.03f);
        const V hip{-.01f,0,.10f};auto turn=[&](V v){return rot(hip+rot(v-hip,{0,1,0},p.stoop),{0,0,1},p.yaw+body);};
        add(p.top,seat+turn({0,0,0})*p.size,p.yaw+body,-p.stoop);
        add(p.head,seat+turn(p.neck)*p.size,p.yaw+look,pitch-.85f*p.stoop,.075f*drift(.29f*p.still,6)-.05f*look);
    }
    return out;
}
}
