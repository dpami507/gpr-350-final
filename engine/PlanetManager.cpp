#include "PlanetManager.h"
#include "Debug.h"

#include "../raylib/src/external/glad.h"
#include "rlgl.h"
#include "raymath.h"

using namespace engine;

PlanetManager::~PlanetManager()
{
	UnloadMaterial(mMaterial);
	for (auto& p : mTextureGroups)
	{
		UnloadTexture(p.second.first);
	}
	UnloadMesh(mSphereMesh);

	rlUnloadShaderBuffer(ssbo0);
	rlUnloadShaderBuffer(ssbo1);
}

void PlanetManager::init(int planetCount)
{
	mColliders.reserve(planetCount);
	mRigidbodies.reserve(planetCount);
	mGravityBodies.reserve(planetCount);

	mSphereMesh = GenMeshSphere(0.5, 16, 16);
	mShader = LoadShader("assets/sphereVert.glsl", "assets/sphereFrag.glsl");
	mShader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocationAttrib(mShader, "instanceTransform");

	mMaterial = LoadMaterialDefault();
	mMaterial.shader = mShader;

	mMaxPlanetCount = planetCount;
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

void PlanetManager::registerPlanet(
	const cyclone::Vector3& pos, const cyclone::Vector3& vel,
	cyclone::real mass, cyclone::real radius,
	const std::string& textureKey)
{
	if (mRegisteredCount >= mMaxPlanetCount)
	{
		Debug::error() << "Allocate more space for planets!";
		return;
	}

	mRigidbodies.emplace_back();
	mColliders.emplace_back(cyclone::SphereCollider(&mRigidbodies[mRigidbodies.size() - 1], cyclone::Matrix4(), radius));
	mGravityBodies.emplace_back(cyclone::GravityBody(&mColliders[mColliders.size() - 1]));

	mRigidbodies[mRigidbodies.size() - 1].setPosition(pos);
	mRigidbodies[mRigidbodies.size() - 1].setLinearVelocity(vel);
	mRigidbodies[mRigidbodies.size() - 1].setMass(mass);
	mRigidbodies[mRigidbodies.size() - 1].setInertiaTensor(cyclone::getSphereInertiaTensor(mass, radius));

	// push back collider to texture
	mTextureGroups[textureKey].second.push_back(&mColliders[mColliders.size() - 1]);
	mRegisteredCount++;
}
void PlanetManager::loadTexture(const std::string& key, const std::string& filepath)
{
	const char* chars = filepath.data();
	Texture2D newTex = LoadTexture(chars);
	mTextureGroups[key].first = newTex;
}

void PlanetManager::integrateRigidbodies(double dt, double timeScale)
{
	for (cyclone::Rigidbody& rb : mRigidbodies)
	{
		rb.integrate(dt, timeScale);
	}
}
void PlanetManager::updateColliders()
{
	for (cyclone::Collider& c : mColliders)
	{
		c.updateInternals();
	}
}
void PlanetManager::calculateGravity()
{
	for (int i = 0; i < mGravityBodies.size(); i++)
	{
		for (int j = i + 1; j < mGravityBodies.size(); j++)
		{
			cyclone::GravityBody::calcGravForce(&mGravityBodies[i], &mGravityBodies[j]);
		}
	}
}

void PlanetManager::loadGravityCompute(const std::string filepath)
{
	char* shaderCode = LoadFileText(filepath.c_str());
	int shaderData = rlCompileShader(shaderCode, RL_COMPUTE_SHADER);
	mComputeShader = rlLoadComputeShaderProgram(shaderData);
	UnloadFileText(shaderCode);
}
void PlanetManager::initGravityBuffers()
{
	mGpuPosMass.resize(mRegisteredCount);
	for (int i = 0; i < mRegisteredCount; i++)
		mGpuPosMass[i] = Vector4({ 0, 0, 0, 0 });

	Vector4* forceAccumulators = (Vector4*)RL_MALLOC(sizeof(Vector4) * mRegisteredCount);
	for (int i = 0; i < mRegisteredCount; i++)
		forceAccumulators[i] = Vector4({ 0,0,0,0 });

	ssbo0 = rlLoadShaderBuffer(mRegisteredCount * sizeof(Vector4), mGpuPosMass.data(), RL_DYNAMIC_COPY);
	ssbo1 = rlLoadShaderBuffer(mRegisteredCount * sizeof(Vector4), forceAccumulators, RL_DYNAMIC_COPY);

	MemFree(forceAccumulators);
}
void PlanetManager::updateGravitySSBO()
{
	for (int i = 0; i < mRegisteredCount; i++)
	{
		cyclone::Vector3 pos = mColliders[i].getAxis(3);
		cyclone::real mass = (mColliders[i].getRigidbody()) ? mColliders[i].getRigidbody()->getMass() : 0;
		mGpuPosMass[i] = Vector4({ pos.x, pos.y, pos.z, mass });
	}

	rlUpdateShaderBuffer(ssbo0, mGpuPosMass.data(), mRegisteredCount * sizeof(Vector4), 0);
}
void PlanetManager::dispatchGravityCompute()
{
	rlEnableShader(mComputeShader);
	rlSetUniform(0, &mRegisteredCount, SHADER_UNIFORM_INT, 1);

	rlBindShaderBuffer(ssbo0, 0);
	rlBindShaderBuffer(ssbo1, 1);

	// We have mPlanetCount/1024 workGroups. Each workgroup has size 1024.
	rlComputeShaderDispatch((mRegisteredCount + 1023) / 1024, 1, 1);

	rlDisableShader();
}
void PlanetManager::readComputeResults()
{
	rlEnableShader(mComputeShader);

	glMemoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);

	// get data from compute shader and upate the rigidbodies
	Vector4* forceAccu = (Vector4*)RL_MALLOC(sizeof(Vector4) * mRegisteredCount);
	rlReadShaderBuffer(ssbo1, forceAccu, sizeof(Vector4) * mRegisteredCount, 0);
	for (int i = 0; i < mRegisteredCount; i++)
	{
		cyclone::Vector3 force = cyclone::Vector3(forceAccu[i].x, forceAccu[i].y, forceAccu[i].z);
		mRigidbodies[i].addForce(force);
	}
	MemFree(forceAccu);

	rlDisableShader();
}