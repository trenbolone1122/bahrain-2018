#include "bridge.h"

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    Scene scene;
    const int image = scene.texture("check.ppm");
    const auto paint = [&] {
        return scene.mat({.75f,.50f,1.f},.24f,.32f,PAINT,.95f,{},image);
    };
    const int first = paint(), identical = paint();
    scene.box({0,0,.5f},{.5f,.5f,.5f},first);
    for (std::size_t i = 0; i < scene.tris.size(); i += 2) scene.tris[i].mat = identical;
    // One metric layup and one object-space layup.
    for (int j = 0; j < 2; ++j) {
        int carbon = scene.mat({.01f,.012f,.014f},.09f,0,CARBON,.9f,{},-2 + j);
        float x = .6f + .2f*j;
        scene.quad({x,0,0},{x+.15f,0,0},{x+.15f,0,.7f},{x,0,.7f},carbon,.15f,.7f);
    }
    int surface = scene.mat({.14f,.16f,.18f},.78f,0,ASPHALT);
    scene.quad({-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0},surface);
    for (float x : {-.75f, .75f})
        scene.rectLight({x,.5f,2.25f},{.5f,0,0},{0,-.2f,.15f},{4,6,8});
    bridge::write(scene, argv[1]);

    Scene palette;
    for (int i = 0; i < 8; ++i) {
        int m = palette.mat({.25f + i*.0001f,.25f,.25f},.5f,0,FABRIC);
        float x = float(i);
        palette.quad({x,0,0},{x+1,0,0},{x+1,1,0},{x,1,0},m);
    }
    bridge::write(palette, argv[2], bridge::Options{5, 2});
    return 0;
}
