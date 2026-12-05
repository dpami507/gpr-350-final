#pragma once
#include <raylib.h>
#include <vector>
#include <unordered_map>
#include "Debug.h"
#include <cyclone/cyclone.h>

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

	inline std::vector<cyclone::SphereCollider>& getColliders() { return mColliders; }

private:
	std::vector<cyclone::SphereCollider> mColliders;
	std::vector<cyclone::Rigidbody> mRigidbodies;
	std::vector<cyclone::GravityBody> mGravityBodies;

	std::unordered_map<std::string, std::pair<Texture2D, std::vector<cyclone::SphereCollider*>>> mTextureGroups;

	Material mMaterial;
	Mesh mSphereMesh;
	Shader mShader;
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