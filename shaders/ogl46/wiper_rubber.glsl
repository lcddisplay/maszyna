// the masks of the wipers worked out from the rubbers of their blades (gfx::wiper_rubber, gl::scene_ubs::wiper_rubber), for the
// glasses of the occupied cab: a channel whose rubber the vehicle gives reads where the rubber went instead of the texture of the
// mask, seen from the eye (the rubber lies on the outer glass, the glass of the cab is drawn inside it). the other channels, the
// glasses outside the cab and the vehicles without the rubbers read the texture. include after the sampler wipermask; call
// wiper_rubber_setup() once at the start of main (the derivatives), then wiper_mask_at() wherever the mask is read

vec3  wr_point;   // the pixel, in the world from the place of the vehicle
vec3  wr_du;      // the change of the place along u and v of the glass
vec3  wr_dv;
vec3  wr_eye;     // the eye, in the world from the place of the vehicle
vec2  wr_coord;   // the uv of the pixel
bool  wr_on;
vec4  wr_mask;    // the masks of the rubbers at the pixel, worked out once (wiper_rubber_setup)
vec4  wr_mask_u;  // and their change along u and v of the glass (0 at the edge of a sweep)
vec4  wr_mask_v;


// whether the place q is near the rubber of a blade kept parallel at the turn t (the rubber from inner along run at rest)
bool wiper_rubber_near(vec2 q, vec2 reach, vec2 inner, vec2 run, float halfwidth, float t)
{
    vec2  shift = vec2(reach.x * cos(t) - reach.y * sin(t), reach.x * sin(t) + reach.y * cos(t)) - reach;
    vec2  from  = q - shift - inner;
    float along = clamp(dot(from, run) / dot(run, run), 0.0, 1.0);
    return length(from - run * along) <= halfwidth * 1.5;
}

// the turn of the arm (0 .. the sweep, radians) at which the rubber of channel c goes over the place q of the plane of its sweep
// (in e1, e2 from the axis), below -1e8 where it doesn't (gfx::wiper_rubber::turn_turned, turn_parallel)
float wiper_rubber_turn(int c, vec2 q)
{
    vec4  g0 = wiper_rubber[c * 5];
    vec4  g2 = wiper_rubber[c * 5 + 2];
    vec4  g3 = wiper_rubber[c * 5 + 3];
    vec4  g4 = wiper_rubber[c * 5 + 4];
    vec2  run = g3.zw - g3.xy;
    float qa  = dot(run, run);
    if (g4.z < 0.5)
    {
        // turned with the arm
        float radius = length(q);
        if ((radius < length(g3.xy) - g2.w) || (radius > length(g3.zw) + g2.w))
            return -1e9;
        float qb = 2.0 * dot(g3.xy, run);
        float qc = dot(g3.xy, g3.xy) - radius * radius;
        float s  = clamp((-qb + sqrt(max(qb * qb - 4.0 * qa * qc, 0.0))) / (2.0 * qa), 0.0, 1.0);
        vec2  rest = g3.xy + run * s;
        float turn = atan(q.y, q.x) - atan(rest.y, rest.x);
        turn = mod(turn + 3.14159265, 6.2831853) - 3.14159265;
        float band = g2.w / max(radius, 1e-3);
        if ((turn < -band) || (turn > g0.w + band))
            return -1e9;
        return clamp(turn, 0.0, g0.w);
    }
    // kept parallel: q = rest + R(turn) reach - reach; past the ends of the sweep, where the blade goes nearly along itself, a
    // place is in the sweep when it is near enough the rubber at that end
    vec2  reach = g4.xy;
    float arm   = length(reach);
    vec2  c2    = q + reach - g3.xy;
    float qb    = -2.0 * dot(c2, run);
    float qc    = dot(c2, c2) - arm * arm;
    float delta = qb * qb - 4.0 * qa * qc;
    float margin = g2.w / max(sqrt(qa), 1e-3);
    bool  nearRest = wiper_rubber_near(q, reach, g3.xy, run, g2.w, 0.0);
    bool  nearFar  = wiper_rubber_near(q, reach, g3.xy, run, g2.w, g0.w);
    float best   = -1e9;
    if (delta >= 0.0)
    {
        for (int k = 0; k < 2; ++k)
        {
            float s = (-qb + ((k == 0) ? -1.0 : 1.0) * sqrt(delta)) / (2.0 * qa);
            if ((s < -margin) || (s > 1.0 + margin))
                continue;
            vec2  v    = c2 - run * s;
            float turn = atan(reach.x * v.y - reach.y * v.x, dot(reach, v));
            if (((turn < 0.0) && !nearRest) || ((turn > g0.w) && !nearFar))
                continue;
            float t = clamp(turn, 0.0, g0.w);
            if ((best < -1e8) || (t < best))
                best = t;
        }
    }
    if (best < -1e8)
    {
        if (nearRest)
            return 0.0;
        if (nearFar)
            return g0.w;
    }
    return best;
}

// the mask of the rubber of channel c at point p seen along d (gfx::wiper_rubber::mask): 0 where it doesn't go, else the place
// of the blade when it went over it, 0.004 .. 1
float wiper_rubber_mask(int c, vec3 p, vec3 d)
{
    vec4  g0 = wiper_rubber[c * 5];
    vec4  g1 = wiper_rubber[c * 5 + 1];
    vec4  g2 = wiper_rubber[c * 5 + 2];
    vec3  axis = g1.xyz;
    float towards = dot(d, axis);
    if (abs(towards) < 1e-4)
        return 0.0;
    vec3  plane = g0.xyz + axis * g1.w;
    vec3  hit   = p + d * (dot(plane - p, axis) / towards);
    vec3  local = hit - g0.xyz;
    vec2  fq    = vec2(dot(local, g2.xyz), dot(local, cross(axis, g2.xyz)));
    float turn  = wiper_rubber_turn(c, fq);
    if (turn < -1e8)
        return 0.0;
    // the arm turns by the smoothstep of the place of the blade (TDynamicObject::UpdateWiper): the place back from the turn
    float t = clamp(turn / g0.w, 0.0, 1.0);
    return max(0.5 - sin(asin(1.0 - 2.0 * t) / 3.0), 0.004);
}

// set up once a pixel, at the start of main (the derivatives)
void wiper_rubber_setup(vec3 pos, vec2 coord)
{
    vec3 dp1  = mat3(inv_view) * dFdx(pos);
    vec3 dp2  = mat3(inv_view) * dFdy(pos);
    vec2 duv1 = dFdx(coord);
    vec2 duv2 = dFdy(coord);
    wr_on = (cab_interior > 0.5) && (cab_interior < 1.5)
         && ((wiper_rubber[0].w > 0.0) || (wiper_rubber[5].w > 0.0) || (wiper_rubber[10].w > 0.0) || (wiper_rubber[15].w > 0.0));
    wr_eye   = (camera_hi.xyz - wiper_origin_hi.xyz) + (camera_lo.xyz - wiper_origin_lo.xyz);
    wr_point = mat3(inv_view) * pos + wr_eye;
    wr_coord = coord;
    float det = duv1.x * duv2.y - duv1.y * duv2.x;
    if (abs(det) < 1e-14)
    {
        wr_du = vec3(0.0);
        wr_dv = vec3(0.0);
    }
    else
    {
        wr_du = (dp1 * duv2.y - dp2 * duv1.y) / det;
        wr_dv = (dp2 * duv1.x - dp1 * duv2.x) / det;
    }
    // the masks of the rubbers worked out once a pixel, at the pixel and 5 mm away along u and v; the places near the pixel the
    // drops read (wiper_mask_at) take them from these, without working the rubbers out again
    wr_mask   = vec4(0.0);
    wr_mask_u = vec4(0.0);
    wr_mask_v = vec4(0.0);
    if (!wr_on)
        return;
    float lu = length(wr_du);
    float lv = length(wr_dv);
    float hu = (lu > 1e-9) ? 0.005 / lu : 0.0;
    float hv = (lv > 1e-9) ? 0.005 / lv : 0.0;
    vec3  pu = wr_point + wr_du * hu;
    vec3  pv = wr_point + wr_dv * hv;
    vec3  d0 = normalize(wr_point - wr_eye);
    vec3  du = normalize(pu - wr_eye);
    vec3  dv = normalize(pv - wr_eye);
    for (int c = 0; c < 4; ++c)
    {
        if (wiper_rubber[c * 5].w <= 0.0)
            continue;
        float m0 = wiper_rubber_mask(c, wr_point, d0);
        wr_mask[c] = m0;
        if (m0 <= 0.0)
            continue;
        float mu = (hu > 0.0) ? wiper_rubber_mask(c, pu, du) : 0.0;
        float mv = (hv > 0.0) ? wiper_rubber_mask(c, pv, dv) : 0.0;
        wr_mask_u[c] = (mu > 0.0) ? (mu - m0) / hu : 0.0;
        wr_mask_v[c] = (mv > 0.0) ? (mv - m0) / hv : 0.0;
    }
}

// the mask of the wipers at a place of the uv near the pixel (the drops read it at their middles): the rubbers from their
// masks at the pixel and their change (wiper_rubber_setup), the other channels from the texture
vec4 wiper_mask_at(vec2 co)
{
    vec4 m = textureLod(wipermask, co, 0.0);
    if (!wr_on)
        return m;
    vec2 off = co - wr_coord;
    for (int c = 0; c < 4; ++c)
    {
        if (wiper_rubber[c * 5].w > 0.0)
            m[c] = (wr_mask[c] > 0.0) ? clamp(wr_mask[c] + wr_mask_u[c] * off.x + wr_mask_v[c] * off.y, 0.004, 1.0) : 0.0;
    }
    return m;
}

// the place of the uv of the glass the eye sees at the rubbers through the pixel: where the ray from the eye through the pixel
// meets the plane of the sweep of the nearest rubber, taken back across that plane onto the glass (as the masks of the
// simulation, the snow and the water, are worked out: across the plane of the sweep). the glasses which keep what the blades
// left in a map of their uv (mat_snow_windscreen) read it there, so the blades wipe where they are seen; f_coord elsewhere
vec2 wiper_rubber_seen(vec2 coord)
{
    if (!wr_on)
        return coord;
    int   nearest = -1;
    float best    = 1e9;
    for (int c = 0; c < 4; ++c)
    {
        if (wiper_rubber[c * 5].w <= 0.0)
            continue;
        float far = length(wr_point - wiper_rubber[c * 5].xyz);
        if (far < best)
        {
            best = far;
            nearest = c;
        }
    }
    if (nearest < 0)
        return coord;
    vec3  axis  = wiper_rubber[nearest * 5 + 1].xyz;
    vec3  plane = wiper_rubber[nearest * 5].xyz + axis * wiper_rubber[nearest * 5 + 1].w;
    vec3  d     = normalize(wr_point - wr_eye);
    float towards = dot(d, axis);
    vec3  normal  = cross(wr_du, wr_dv);
    if ((abs(towards) < 1e-3) || (dot(normal, normal) < 1e-20))
        return coord;
    normal = normalize(normal);
    vec3  hit  = wr_point + d * (dot(plane - wr_point, axis) / towards);
    float across = dot(axis, normal);
    if (abs(across) < 1e-3)
        return coord;
    vec3  back = hit - axis * (dot(hit - wr_point, normal) / across) - wr_point;
    // the shift along the glass in its uv: the least squares of du u + dv v = back
    float aa = dot(wr_du, wr_du);
    float ab = dot(wr_du, wr_dv);
    float bb = dot(wr_dv, wr_dv);
    float det = aa * bb - ab * ab;
    if (abs(det) < 1e-20)
        return coord;
    float bu = dot(wr_du, back);
    float bv = dot(wr_dv, back);
    return coord + vec2(bb * bu - ab * bv, aa * bv - ab * bu) / det;
}
