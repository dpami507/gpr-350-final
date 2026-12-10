#version 430

// Compute shader made by David Amidon to take gravity code written by Jace and
// run it on the GPU in parallel to run faster, rather than n^2 on the CPU for
// thousands of objects 

layout (local_size_x = 1024, local_size_y = 1, local_size_z = 1) in;

layout (std430, binding = 0) buffer ssbo0 {vec4 posMass[];}; // x, y, z, mass
layout (std430, binding = 1) buffer ssbo1 {vec4 forceAccumulators[];};

layout(location = 0) uniform int totalPlanetCount;

const float GRAVCONST = 2.67 * pow(10, -32);

void main()
{
	// index is the currentPlanet to work on, each invocation handles a planet
	uint index = gl_GlobalInvocationID.x;

	// gaurd to stop testing planets that dont exist
	if(index >= totalPlanetCount) return;

	vec3 pos = posMass[index].xyz;
	float mass = posMass[index].w;
	vec3 finalForce = {0,0,0};

	for (uint i = 0; i < totalPlanetCount; i++)
	{
		if(i == index) continue;
		// the math to do
		vec3 diff = pos.xyz - posMass[i].xyz;

		float distSquared = dot(diff, diff);
		if(distSquared < 0.0001)
			distSquared = 0.0001;
		float inv = inversesqrt(distSquared);

		float newMag = GRAVCONST * (mass * posMass[i].w) * inv * inv * inv;

		finalForce += -diff * newMag;
	}

	// set final force
	forceAccumulators[index] = vec4(finalForce, 0);
}