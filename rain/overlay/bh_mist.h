// Fine atomised tyre spray for the onboard camera: a lit volume in linear HDR. Owner: shader_engineer (bh_mist.cpp).
#pragma once
#include "optix_api.h"
namespace bh{
// Call after render() with keepHdr and before glass::expose(). Changes film.hdr only; hdr, depth and size are read.
// The lens must ride on car 44 (parent 1) or be a fixed world camera. t is race time, shutter the exposure in seconds.
// wetness 0 returns at once and 1 is a soaked track; nothing else ramps it. Every value is a pure function of the arguments.
// Up to 8 threads (BH_MIST_THREADS lowers that). Resolved drops and streaks belong to bh_ejecta.
void mist(Film& film,const Camera& lens,double t,double shutter,float wetness);
}
