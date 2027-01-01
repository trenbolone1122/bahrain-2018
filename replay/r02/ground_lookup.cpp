// Reuse the original production ground, not an image silhouette or a flat plane.
#include "bh_track.h"
#include <cstdio>
int main() {
    float row[3881];
    for (int i=0; i<=6000; ++i) {
        for (int j=0; j<=3880; ++j)
            row[j]=bh::ground(-640.f+.25f*i,-900.f+.25f*j);
        if (std::fwrite(row,sizeof(float),3881,stdout)!=3881) return 1;
    }
    return 0;
}
