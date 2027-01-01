#include "film_curve.h"
#include "shader_types.h"

kernel void averageNearCells(uint2 at [[thread_position_in_grid]],
                             constant BloomGrid& grid [[buffer(kNearGridBuffer)]],
                             device float4* averagesAndCounts [[buffer(kNearBloomBuffer)]],
                             texture2d<float, access::read> light [[texture(kLightTexture)]]) {
    const uint2 from = at * grid.cellPixels;
    const uint2 to = min(from + grid.cellPixels, uint2(light.get_width(), light.get_height()));
    float3 sum = float3(0.0f);
    for (uint y = from.y; y < to.y; ++y) {
        float3 rowSum = float3(0.0f);
        for (uint x = from.x; x < to.x; ++x) rowSum += light.read(uint2(x, y)).xyz;
        sum += rowSum;
    }
    const float count = float((to.x - from.x) * (to.y - from.y));
    averagesAndCounts[at.y * grid.cells.x + at.x] = float4(sum / count, count);
}

kernel void averageFarCells(uint2 at [[thread_position_in_grid]],
                            constant BloomGrid& nearGrid [[buffer(kNearGridBuffer)]],
                            device const float4* nearAveragesAndCounts [[buffer(kNearBloomBuffer)]],
                            constant BloomGrid& farGrid [[buffer(kFarGridBuffer)]],
                            device float4* farAveragesAndCounts [[buffer(kFarBloomBuffer)]]) {
    const uint2 from = at * kNearCellsPerFarCell;
    const uint2 to = min(from + kNearCellsPerFarCell, nearGrid.cells);
    float4 sum = float4(0.0f);
    for (uint y = from.y; y < to.y; ++y) {
        for (uint x = from.x; x < to.x; ++x) {
            const float4 cell = nearAveragesAndCounts[y * nearGrid.cells.x + x];
            sum += float4(cell.xyz * cell.w, cell.w);
        }
    }
    farAveragesAndCounts[at.y * farGrid.cells.x + at.x] = float4(sum.xyz / sum.w, sum.w);
}

namespace pathtracer {

inline float3 interpolatedBloom(device const float4* averages, constant BloomGrid& grid, float2 pixelPosition) {
    const float2 cell = clamp(pixelPosition / float(grid.cellPixels) - 0.5f, 0.0f, float2(grid.cells - 1u));
    const uint2 low = uint2(cell);
    const uint2 high = min(low + 1u, grid.cells - 1u);
    const float2 fraction = cell - float2(low);
    const uint upperRow = low.y * grid.cells.x;
    const uint lowerRow = high.y * grid.cells.x;
    const float3 above = mix(averages[upperRow + low.x].xyz, averages[upperRow + high.x].xyz, fraction.x);
    const float3 below = mix(averages[lowerRow + low.x].xyz, averages[lowerRow + high.x].xyz, fraction.x);
    return mix(above, below, fraction.y);
}

// With a check while the shader runs instead of kOfSensor, pictures without a sensor come out a little different.
template <bool kOfSensor>
inline uchar3 developedColor(float3 light, float3 bloom, uint2 at, uint width, uint height, constant Sensor& sensor) {
    float3 color;
    if constexpr (kOfSensor) color = developPixelOfSensor(light, bloom, at.x, at.y, int(width), int(height), sensor);
    else color = developPixel(light, bloom, at.x, at.y, int(width), int(height));
    return uchar3(clamp(color + 0.5f, 0.0f, 255.0f));
}

}

template <bool kOfSensor>
kernel void developAny(uint2 at [[thread_position_in_grid]],
                       constant BloomGrid& nearGrid [[buffer(kNearGridBuffer)]],
                       device const float4* nearBloom [[buffer(kNearBloomBuffer)]],
                       constant BloomGrid& farGrid [[buffer(kFarGridBuffer)]],
                       device const float4* farBloom [[buffer(kFarBloomBuffer)]],
                       device uchar* print [[buffer(kPrintBuffer)]],
                       constant Sensor& sensor [[buffer(kSensorBuffer)]],
                       texture2d<float, access::read> light [[texture(kLightTexture)]]) {
    const float2 pixelCentre = float2(at) + 0.5f;
    const float3 bloom = 0.5f * (interpolatedBloom(nearBloom, nearGrid, pixelCentre) +
                                interpolatedBloom(farBloom, farGrid, pixelCentre));
    const uint width = light.get_width();
    const uchar3 color = developedColor<kOfSensor>(light.read(at).xyz, bloom, at, width, light.get_height(), sensor);
    device uchar* rgb = print + (at.y * width + at.x) * 3;
    rgb[0] = color.x;
    rgb[1] = color.y;
    rgb[2] = color.z;
}

template [[host_name("developPrint")]] kernel decltype(developAny<false>) developAny<false>;
template [[host_name("developPrintOfSensor")]] kernel decltype(developAny<true>) developAny<true>;
