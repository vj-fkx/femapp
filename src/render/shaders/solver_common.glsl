// Feature 038 (design 5.5): shared by the shaders of the GPU solver. One
// vector value holds LANES systems.
#if LANES == 4
#define VALUE vec4
#else
#define VALUE float
#endif

// Rows of blocks per workgroup, as SlicedMatrix::kSliceRows.
const uint kRows = 64u;
const uint kNone = 0xFFFFFFFFu;

// Values of the state buffer.
const uint kRz = 0u;
const uint kAlpha = 1u;
const uint kBeta = 2u;
const uint kActive = 3u;
const uint kResidual = 4u;   // squared
const uint kIndefinite = 5u;
const uint kIterations = 6u; // of each lane

layout(std140, binding = 0) uniform Parameters
{
    vec4 target;  // squared residual where each lane stops
    uint slices;
    uint groups;  // of the coarse space
    uint mode;    // 1: the start from a new residual
    uint fresh;   // 1: the solution starts from zero
} parameters;
