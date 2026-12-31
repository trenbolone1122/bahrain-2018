#pragma once
// Rain water on the ground and on tyres. Included by shading.cuh inside namespace sh, after waterFresnel() and bump().
// Only runs when World::wetness is above 0. Owner: optix_engineer.
//
// The dry finish is shaded first and stays underneath: its colour map, binder relief and paint wear are all kept. Water is
// then added as a depth over that same relief, so stones, chipped paint and rolling marks break the film where they stand
// proud of it. A film is a second, clear interface: it mirrors the scene by ordinary ray tracing and dims what lies below.
//
// Physical: exact Fresnel for water, n = 1.333; darkening of a wet diffuser after Angstrom; the grain below a film loses its
//   own reflection because water nearly matches its index; surface slopes are Gaussian, as in river_ripple.cuh.
// Authored: where the water lies, its depth, ripple steepness and the width of the thin film's reflection. Not measured here.

struct Film { float cover, pool, a2, sx, sy; };  // share under water, share too deep to follow the grain, slope variance x2, slopes

SH_FN float wetTone(float a, float k) { return lerpf(a, a / (1.777f * (1.f - a) + a), k); }  // Angstrom 1925, n^2 = 1.777
SH_FN F3 wetTone(F3 a, float k) { a = vmin(a, f3(.98f)); return F3(wetTone(a.x, k), wetTone(a.y, k), wetTone(a.z, k)); }

// Low ground, about -.5 to .5. c is world metres. Runs along both straights and has no direction in the corners.
SH_FN float wetBasin(F2 c, float foot) {
    float home = (1.f - smooth(640.f, 703.f, c.x)) * (1.f - smooth(15.f, 35.f, fabsf(c.y)));
    float back = smooth(99.f, 199.f, -c.y) * smooth(500.f, 616.f, c.x), laid = sat(home + back);
    F2 u(c.x - 689.625f, c.y + 305.154f), road = back > .5f ? F2(-.14862f * u.x - .98889f * u.y, .98889f * u.x - .14862f * u.y) : c;
    float wide = gnoise(c * (1.f / 5.3f), 30101u).x, mid = gnoise(c * (1.f / .93f), 30102u).x, tight = gnoise(c * (1.f / .21f), 30103u).x * resolved(foot, .21f);
    float edge = road.y + .11f * mid + .021f * tight;  // broken banks, never ruled lines
    float rut = gnoise(F2(road.x * .071f, edge * .83f), 30104u).x, seam = gnoise(F2(road.x * .19f, edge * 4.7f), 30105u).x, line = gnoise(F2(road.x * .55f, edge * 17.f), 30106u).x * resolved(foot, .06f);
    return lerpf(.62f * wide + .50f * mid + .20f * tight, .30f * wide + .26f * mid + .16f * tight + .52f * rut + .34f * seam + .15f * line, laid);
}

// relief: height of the grain, about -.6 to .8, already faded where the ray cannot resolve it. seen: 0 when it cannot.
// level: raises or lowers the water for this finish. stretch: how much longer than wide a pixel is on the ground.
// t: film lap time, seconds.
SH_FN Film wetFilm(F2 c, float foot, float wet, float relief, float seen, float level, float flatness, float thin, float stretch, float t) {
    Film w;
    float basin = wetBasin(c, foot), depth = lerpf(-.95f, .398f, wet) + level + 1.87f * basin, soft = .30f * (1.f - seen);
    w.cover = smooth(0.f, .10f, wet) * smooth(-.22f - soft, .40f + soft, depth - relief);
    w.pool = flatness * w.cover * smooth(.56f, 1.00f, depth - .25f * relief);
    // Wind ripples on standing water. Each layer moves at about the speed a wave of its length has in shallow water.
    F3 a = gnoise(F2((c.x + .21f * t) * (1.f / .115f), (c.y - .13f * t) * (1.f / .074f)), 30107u);
    F3 b = gnoise(F2((c.x - .16f * t) * (1.f / .034f), (c.y - .19f * t) * (1.f / .041f)), 30108u);
    const float reach = foot * sqrtf(stretch);  // ripples shorter than a pixel turn into roughness, not noise
    float va = resolved(reach, .09f), vb = resolved(reach, .036f), gust = .55f + .9f * sat(.5f + gnoise(c * (1.f / 1.7f), 30109u).x);
    float ka = .017f * gust * w.pool, kb = .013f * gust * w.pool;
    w.sx = ka * va * a.y + kb * vb * b.y; w.sy = ka * va * a.z + kb * vb * b.z;
    float still = .0135f, fine = thin * (1.14f - .47f * basin);
    w.a2 = lerpf(fine * fine, still * still, w.pool) + 2.f * (ka * ka * (1.f - va * va) + kb * kb * (1.f - vb * vb));
    return w;
}
