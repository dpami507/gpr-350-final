#version 430

layout (local_size_x = 1024, local_size_y = 1, local_size_z = 1) in;

layout (std430, binding = 0) buffer ssbo0 {vec4 positions[];};
layout (std430, binding = 1) buffer ssbo1 {float masses[];};
layout (std430, binding = 2) buffer ssbo2 {vec4 forceAccumulators[];};

layout(location = 0) uniform int totalPlanetCount;

const float GRAVCONST = 6.67 * pow(10, -5);

void main()
{
	// index is the currentPlanet to work on, each invocation handles a planet
	uint index = gl_GlobalInvocationID.x;

	// gaurd to stop testing planets that dont exist
	if(index >= totalPlanetCount) return;

	vec3 pos = positions[index].xyz;
	float mass = masses[index];
	vec3 finalForce = {0,0,0};

	for (uint i = 0; i < totalPlanetCount; i++)
	{
		if(i == index) continue;
		// the math to do
		vec3 diff = pos.xyz - positions[i].xyz;
		float dist = length(diff);
		// break early if on top of each other
		if(dist <= 0) continue;

		vec3 dir = normalize(diff);

		float newMag = mass * (GRAVCONST * masses[i]) / (dist * dist);

		finalForce += -dir * newMag;
	}

	// set final force
	forceAccumulators[index] = vec4(finalForce, 0);
}