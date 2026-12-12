texture2D WorldDepth : DEPTH;
sampler2D WorldDepthSample
{
    Texture = WorldDepth;
    MinFilter = POINT;
    MagFilter = POINT;
    MipFilter = POINT;
    AddressU = CLAMP;
    AddressV = CLAMP;
};

texture2D DepthOutput
{
    Width = 320;
    Height = 200;
    Format = R32F;
};
sampler2D DepthOutputSample { Texture = DepthOutput; };

void DepthVertex(uint id : SV_VertexID, out float4 position : SV_Position, out float2 uv : TEXCOORD)
{
    uv = float2((id << 1) & 2, id & 2);
    position = float4(uv * float2(2, -2) + float2(-1, 1), 0, 1);
}

float DepthPixel(float4 position : SV_Position, float2 uv : TEXCOORD) : SV_Target
{
    return tex2D(WorldDepthSample, uv).r;
}

technique GtaRobonixDepth
{
    pass
    {
        VertexShader = DepthVertex;
        PixelShader = DepthPixel;
        RenderTarget = DepthOutput;
    }
}
