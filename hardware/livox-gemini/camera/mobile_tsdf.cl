__kernel void integrate(__global float4 *field, __global const int4 *blocks,
                        __global const ushort *depth, __global const uchar4 *rgba,
                        __constant const float *camera, int width, int height,
                        int edge, float voxel, float truncation, float max_depth)
{
    const int i = get_global_id(0);
    const int cells = edge * edge * edge;
    const int local_id = i % cells;
    const int3 address = blocks[i / cells].xyz * edge +
        (int3)(local_id / (edge * edge), (local_id / edge) % edge, local_id % edge);
    const float4 world = (float4)((convert_float3(address) + 0.5f) * voxel, 1.0f);
    const float x = dot(vload4(0, camera), world);
    const float y = dot(vload4(1, camera), world);
    const float z = dot(vload4(2, camera), world);
    if (z < 0.25f || z > max_depth + truncation)
        return;

    const int u = convert_int_rte(camera[12] * x / z + camera[14]);
    const int v = convert_int_rte(camera[13] * y / z + camera[15]);
    if (u < 0 || u >= width || v < 0 || v >= height)
        return;
    const int pixel = v * width + u;
    const float observed = depth[pixel] * 0.001f;
    const float sdf = observed - z;
    if (observed < 0.28f || observed > max_depth || fabs(sdf) > truncation)
        return;

    float4 old = field[i];
    old.x = (old.x * old.y + sdf / truncation) / (old.y + 1.0f);
    old.y = fmin(old.y + 1.0f, 32.0f);
    const uchar4 color = rgba[pixel];
    if (color.w && fabs(sdf) <= 1.5f * voxel) {
        const uint rgb = as_uint(old.z);
        const float3 previous = convert_float3((uchar3)(rgb >> 16, rgb >> 8, rgb));
        const uchar3 current = convert_uchar3_sat_rte((previous * old.w + convert_float3(color.xyz)) / (old.w + 1.0f));
        old.z = as_float(((uint)current.x << 16) | ((uint)current.y << 8) | (uint)current.z);
        old.w = fmin(old.w + 1.0f, 16.0f);
    }
    field[i] = old;
}
