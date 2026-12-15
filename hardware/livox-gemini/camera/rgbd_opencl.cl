#pragma OPENCL EXTENSION cl_khr_fp64 : enable


double3 transform_point(double3 xyz, __constant double *extrinsics)
{
    return (double3)(dot(vload3(0, extrinsics), xyz),
                     dot(vload3(1, extrinsics), xyz),
                     dot(vload3(2, extrinsics), xyz)) + vload3(3, extrinsics);
}

void update_nearest(double4 pixel, int width, volatile __global uint *nearest)
{
    if (pixel.w != 0.0) {
        // Positive finite floats and their unsigned bit patterns have the same order.
        atomic_min(nearest + convert_int_rte(pixel.y) * width + convert_int_rte(pixel.x),
                   as_uint(convert_float(pixel.z)));
    }
}

double4 project_rgb_pixel(double3 rgb, int color_width, int color_height, __constant double *calibration)
{
    if (rgb.z <= 0.1)
        return (double4)(0.0);
    const double x = rgb.x / rgb.z;
    const double y = rgb.y / rgb.z;
    const double r2 = x * x + y * y;
    const double r4 = r2 * r2;
    const double r6 = r4 * r2;
    const double k1 = calibration[8], k2 = calibration[9], p1 = calibration[10];
    const double p2 = calibration[11], k3 = calibration[12], k4 = calibration[13];
    const double k5 = calibration[14], k6 = calibration[15];
    const double radial = (1.0 + k1*r2 + k2*r4 + k3*r6) / (1.0 + k4*r2 + k5*r4 + k6*r6);
    const double u = calibration[4] * (x*radial + 2.0*p1*x*y + p2*(r2 + 2.0*x*x)) + calibration[6];
    const double v = calibration[5] * (y*radial + p1*(r2 + 2.0*y*y) + 2.0*p2*x*y) + calibration[7];
    if (!isfinite(u) || !isfinite(v) || u < 0 || v < 0 || u >= color_width-1 || v >= color_height-1)
        return (double4)(0.0);

    return (double4)(u, v, rgb.z, 1.0);
}

__kernel void project_depth(__global const ushort *depth, int width, int color_width,
                            int color_height, float scale_mm, __constant double *calibration,
                            __global float4 *points, __global double4 *projected,
                            volatile __global uint *nearest)
{
    const int i = get_global_id(0);
    const ushort sample = depth[i];
    const float z = convert_float(sample) * scale_mm / 1000.0f;
    points[i] = (float4)(0.0f);
    projected[i] = (double4)(0.0);
    if (sample == 0 || sample == 65535 || z <= 0.25f || z >= 10.0f)
        return;

    const double3 point = (double3)(
        (i % width - calibration[2]) * z / calibration[0],
        (i / width - calibration[3]) * z / calibration[1], z);
    points[i] = (float4)(convert_float3(point), 1.0f);

    const double3 rgb = transform_point(point, calibration + 16);
    const double4 uv = project_rgb_pixel(rgb, color_width, color_height, calibration);
    projected[i] = uv;
    update_nearest(uv, color_width, nearest);
}

__kernel void color_visible(__global const double4 *projected, __global const uchar *source,
                            __global const uint *nearest, int width,
                            __global uchar4 *colors)
{
    const int i = get_global_id(0);
    const double4 p = projected[i];
    colors[i] = (uchar4)(0);
    if (p.w == 0 || p.z > (double)as_float(nearest[convert_int_rte(p.y)*width + convert_int_rte(p.x)]) + 0.025)
        return;

    const int u = convert_int_rtz(p.x), v = convert_int_rtz(p.y);
    const double du = p.x - u, dv = p.y - v;
    const uchar3 a = vload3(v*width+u, source);
    const uchar3 b = vload3(v*width+u+1, source);
    const uchar3 c = vload3((v+1)*width+u, source);
    const uchar3 d = vload3((v+1)*width+u+1, source);
    const double3 rgb = convert_double3(a)*(1-du)*(1-dv) + convert_double3(b)*du*(1-dv)
                      + convert_double3(c)*(1-du)*dv + convert_double3(d)*du*dv;
    colors[i] = (uchar4)(convert_uchar3_sat_rte(rgb), 1);
}

int4 make_triangle(int3 indices, int3 pixels, __global const float4 *points,
                   __global const uchar4 *colors)
{
    if (!colors[pixels.x].w || !colors[pixels.y].w || !colors[pixels.z].w)
        return (int4)(-1);
    const float a = points[pixels.x].z, b = points[pixels.y].z, c = points[pixels.z].z;
    const float nearest = fmin(a, fmin(b, c));
    if (fmax(a, fmax(b, c)) - nearest >= 0.035f + 0.026f * nearest)
        return (int4)(-1);
    return (int4)(indices, 0);
}

__kernel void build_faces(__global const float4 *points, __global const uchar4 *colors,
                          int width, int stride, int sampled_width,
                          __global int4 *first, __global int4 *second)
{
    const int i = get_global_id(0);
    const int x = i % (sampled_width-1), y = i / (sampled_width-1);
    const int a = y*sampled_width+x, b = a+1, c = a+sampled_width, d = c+1;
    const int pixel = y*stride*width + x*stride;
    const int right = pixel+stride, below = pixel+stride*width;
    first[i] = make_triangle((int3)(a, c, b), (int3)(pixel, below, right), points, colors);
    second[i] = make_triangle((int3)(c, d, b), (int3)(below, below+stride, right), points, colors);
}

__kernel void project_livox(__global const float4 *input, int color_width, int color_height,
                            __constant double *calibration, __constant double *lidar_to_rgb,
                            __global float4 *points, __global double4 *projected,
                            volatile __global uint *nearest)
{
    const int i = get_global_id(0);
    const float4 raw = input[i];
    if (!all(isfinite(raw.xyz)) || all(raw.xyz == (float3)(0.0f))) {
        points[i] = (float4)(0.0f, 0.0f, 0.0f, -1.0f);
        projected[i] = (double4)(0.0);
        return;
    }
    const double3 point = transform_point(convert_double3(raw.xyz), lidar_to_rgb);
    points[i] = (float4)(convert_float3(point), raw.w);
    const double4 uv = point.z > 0.25 && point.z < 12.0
        ? project_rgb_pixel(point, color_width, color_height, calibration) : (double4)(0.0);
    projected[i] = uv;
    update_nearest(uv, color_width, nearest);
}

__kernel void pack_live_points(__global const float4 *points, __global const uchar4 *colors,
                               __constant double *calibration, int depth_frame,
                               __global float4 *output)
{
    const int i = get_global_id(0);
    uchar4 color = colors[i];
    const float4 sample = points[i];
    if ((depth_frame && color.w == 0) || (!depth_frame && sample.w < 0.0f)) {
        output[i] = (float4)(0.0f);
        return;
    }
    float3 point = sample.xyz;
    if (depth_frame) {
        point = convert_float3(transform_point(convert_double3(point), calibration + 16));
    } else if (color.w == 0) {
        const uchar gray = convert_uchar_sat_rte(65.0f + 0.62f * sample.w);
        color = (uchar4)(gray, gray, gray, 1);
    }
    const uint rgb = ((uint)color.x << 16) | ((uint)color.y << 8) | (uint)color.z;
    output[i] = (float4)(point, as_float(rgb));
}
