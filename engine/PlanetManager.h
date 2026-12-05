#pragma once
#include <raylib.h>
#include <vector>
#include <unordered_map>
#include "Debug.h"
#include <cyclone/cyclone.h>

#include "../raylib/src/external/glad.h"

using namespace engine;

class PlanetManager
{
public:
	PlanetManager() = default;
	~PlanetManager()
	{
		UnloadMaterial(mMaterial);
		for (auto& p : mTextureGroups)
		{
			UnloadTexture(p.second.first);
		}
		UnloadMesh(mSphereMesh);

		rlUnloadShaderBuffer(ssbo0);
		rlUnloadShaderBuffer(ssbo1);
		rlUnloadShaderBuffer(ssbo2);
	}

	void init(int planetCount);
	void draw();

	void registerPlanet(const cyclone::Vector3& pos, const cyclone::Vector3& vel, cyclone::real mass, cyclone::real radius, const std::string& textureKey);
	void loadTexture(const std::string& key, const std::string& filepath);

	void integrateRigidbodies(double dt)
	{
		for (cyclone::Rigidbody& rb : mRigidbodies)
		{
			rb.integrate(dt);
		}
	}
	void updateColliders()
	{
		for (cyclone::Collider& c : mColliders)
		{
			c.updateInternals();
		}
	}
	void calculateGravity()
	{
		for (int i = 0; i < mGravityBodies.size(); i++)
		{
			for (int j = i + 1; j < mGravityBodies.size(); j++)
			{
				cyclone::GravityBody::calcGravForce(&mGravityBodies[i], &mGravityBodies[j]);
			}
		}
	}

	void loadGravityCompute(const std::string filepath)
	{
		char* shaderCode = LoadFileText(filepath.c_str());
		int shaderData = rlCompileShader(shaderCode, RL_COMPUTE_SHADER);
		mComputeShader = rlLoadComputeShaderProgram(shaderData);
		UnloadFileText(shaderCode);
	}
	void initGravityBuffers()
	{
		mGpuPositions.resize(mPlanetCount);
		for (int i = 0; i < mPlanetCount; i++)
			mGpuPositions[i] = Vector4({ 0, 0, 0, 0 });

		float* masses = (float*)RL_MALLOC(sizeof(float) * mPlanetCount);
		for (int i = 0; i < mPlanetCount; i++)
			masses[i] = (mColliders[i].getRigidbody() != nullptr) ? mColliders[i].getRigidbody()->getMass() : 0;

		Vector4* forceAccumulators = (Vector4*)RL_MALLOC(sizeof(Vector4) * mPlanetCount);
		for (int i = 0; i < mPlanetCount; i++)
			forceAccumulators[i] = Vector4({ 0,0,0,0 });

		ssbo0 = rlLoadShaderBuffer(mPlanetCount * sizeof(Vector4), mGpuPositions.data(), RL_DYNAMIC_COPY);
		ssbo1 = rlLoadShaderBuffer(mPlanetCount * sizeof(float), masses, RL_DYNAMIC_COPY);
		ssbo2 = rlLoadShaderBuffer(mPlanetCount * sizeof(Vector4), forceAccumulators, RL_DYNAMIC_COPY);

		MemFree(masses);
		MemFree(forceAccumulators);
	}
	void updateGravitySSBO()
	{
		for (int i = 0; i < mPlanetCount; i++)
		{
			cyclone::Vector3 pos = mColliders[i].getAxis(3);
			mGpuPositions[i] = Vector4({ pos.x, pos.y, pos.z, 0 });
		}

		rlUpdateShaderBuffer(ssbo0, mGpuPositions.data(), mPlanetCount * sizeof(Vector4), 0);
	}
	void dispatchGravityCompute()
	{
		rlEnableShader(mComputeShader);

		// Set our parameters. The indices are set in the shader.
		rlSetUniform(0, &mPlanetCount, SHADER_UNIFORM_INT, 1);

		rlBindShaderBuffer(ssbo0, 0);
		rlBindShaderBuffer(ssbo1, 1);
		rlBindShaderBuffer(ssbo2, 2);

		// We have mPlanetCount/1024 workGroups. Each workgroup has size 1024.
		rlComputeShaderDispatch((mPlanetCount + 1023) / 1024, 1, 1);

		rlDisableShader();
	}
	void readComputeResults()
	{
		rlEnableShader(mComputeShader);

		glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);

		// get data from compute shader and upate the rigidbodies
		Vector4* forceAccu = (Vector4*)RL_MALLOC(sizeof(Vector4) * mPlanetCount);
		rlReadShaderBuffer(ssbo2, forceAccu, sizeof(Vector4) * mPlanetCount, 0);
		for (int i = 0; i < mPlanetCount; i++)
		{
			cyclone::Vector3 force = cyclone::Vector3(forceAccu[i].x, forceAccu[i].y, forceAccu[i].z);
			mRigidbodies[i].addForce(force);
		}
		MemFree(forceAccu);

		rlDisableShader();
	}

	inline std::vector<cyclone::SphereCollider>& getColliders() { return mColliders; }

private:
	std::vector<cyclone::SphereCollider> mColliders;
	std::vector<cyclone::Rigidbody> mRigidbodies;
	std::vector<cyclone::GravityBody> mGravityBodies;

	std::unordered_map<std::string, std::pair<Texture2D, std::vector<cyclone::SphereCollider*>>> mTextureGroups;

	Material mMaterial;
	Mesh mSphereMesh;
	Shader mShader;

	int mPlanetCount = 0;

	// Compute Shader
	int mComputeShader = 0;
	std::vector<Vector4> mGpuPositions;
	int ssbo0 = 0;
	int ssbo1 = 1;
	int ssbo2 = 2;
};

void PlanetManager::init(int planetCount)
{
	mColliders.reserve(planetCount);
	mRigidbodies.reserve(planetCount);
	mGravityBodies.reserve(planetCount);

	mSphereMesh = GenMeshSphere(0.5, 8, 8);
	mShader = LoadShader("assets/sphereVert.glsl", "assets/sphereFrag.glsl");
	mShader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocationAttrib(mShader, "instanceTransform");

	mMaterial = LoadMaterialDefault();
	mMaterial.shader = mShader;

	mPlanetCount = planetCount;
}
void PlanetManager::loadTexture(const std::string& key, const std::string& filepath)
{
	const char* chars = filepath.data();
	Texture2D newTex = LoadTexture(chars);
	mTextureGroups[key].first = newTex;
}
void PlanetManager::registerPlanet(
	const cyclone::Vector3& pos, 
	const cyclone::Vector3& vel, 
	cyclone::real mass, 
	cyclone::real radius,
	const std::string& textureKey)
{
	mRigidbodies.emplace_back();
	mColliders.emplace_back(cyclone::SphereCollider(&mRigidbodies[mRigidbodies.size() - 1], cyclone::Matrix4(), radius));
	mGravityBodies.emplace_back(cyclone::GravityBody(&mColliders[mColliders.size() - 1]));

	mRigidbodies[mRigidbodies.size() - 1].setPosition(pos);
	mRigidbodies[mRigidbodies.size() - 1].setLinearVelocity(vel);
	mRigidbodies[mRigidbodies.size() - 1].setMass(mass);

	// push back collider to texture
	mTextureGroups[textureKey].second.push_back(&mColliders[mColliders.size() - 1]);
}

void PlanetManager::draw()

{
	for (auto& g : mTextureGroups)
	{
		mMaterial.maps[MATERIAL_MAP_DIFFUSE].texture = g.second.first;

		Matrix* sphereMatricies = (Matrix*)MemAlloc(g.second.second.size() * sizeof(Matrix));
		for (int i = 0; i < g.second.second.size(); i++)
		{
			cyclone::SphereCollider* col = g.second.second[i];
			sphereMatricies[i] = MatrixScale(col->getRadius(), col->getRadius(), col->getRadius()) * ew::CTR(col->getTransform());
		}
		DrawMeshInstanced(mSphereMesh, mMaterial, sphereMatricies, g.second.second.size());

		MemFree(sphereMatricies);
	}
}