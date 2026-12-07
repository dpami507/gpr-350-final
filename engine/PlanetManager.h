#pragma once
#include <raylib.h>
#include <vector>
#include <unordered_map>
#include <cyclone/cyclone.h>

#include <ew/conversions.h>

class PlanetManager
{
public:
	PlanetManager() = default;
	~PlanetManager();

	void init(int planetCount);
	void draw();

	void registerPlanet(const cyclone::Vector3& pos, const cyclone::Vector3& vel, cyclone::real mass, cyclone::real radius, const std::string& textureKey);
	void loadTexture(const std::string& key, const std::string& filepath);

	void integrateRigidbodies(double dt, double timeScale);
	void updateColliders();
	void calculateGravity();

	void loadGravityCompute(const std::string filepath);
	void initGravityBuffers();
	void updateGravitySSBO();
	void dispatchGravityCompute();
	void readComputeResults();

	inline int getRegisteredPlanetCount() { return mRegisteredCount; }
	inline std::vector<cyclone::SphereCollider>& getColliders() { return mColliders; }

	static float getOrbitalSpeed(float gravityConstant, float bodyToOrbitMass, float distFromBodyToOrbit)
	{
		return sqrt(gravityConstant * bodyToOrbitMass / distFromBodyToOrbit);
	}

private:
	std::vector<cyclone::SphereCollider> mColliders;
	std::vector<cyclone::Rigidbody> mRigidbodies;
	std::vector<cyclone::GravityBody> mGravityBodies;

	std::unordered_map<std::string, std::pair<Texture2D, std::vector<cyclone::SphereCollider*>>> mTextureGroups;

	Material mMaterial;
	Mesh mSphereMesh;
	Shader mShader;

	int mMaxPlanetCount = 0;
	int mRegisteredCount = 0;

	// Compute Shader
	int mComputeShader = 0;
	std::vector<Vector4> mGpuPosMass;
	int ssbo0 = 0;
	int ssbo1 = 1;
};