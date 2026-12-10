#pragma once

#include "collider.h"
#include "core.h"

/*

	JACE STEVENSON
	I Wrote this entire file along with the cpp which also has this comment.

	A large change I could have done but it is too late is that I could have made a gravity body manager rather than an object
	based class I could have it hold other colliders and apply the gravity to everything under its control. It would most likely
	not change the efficiency of the code much or at all and might even make main harder to read as you would have to go to this
	file but just putting this thought here because it cross my mind.

*/

namespace cyclone
{

	//reduced by a factor of 10^6
	const static real GRAVCONST = 2.67 * pow(10, -32);

	class GravityBody
	{
	public:

		GravityBody();
		GravityBody(SphereCollider* sphereCol);
		GravityBody(Vector3 pos, real radius);
		~GravityBody() {}

		void update();
		void integrate(real dt) { mCol->getRigidbody()->integrate(dt); };

		static void calcGravForce(GravityBody* a, GravityBody* b);

		Vector3 getAxis(const uint8_t index) { return mCol->getAxis(index); }
		void setOffset(const Vector3& position) { mCol->setOffset(position); }
		void setOrientation(const Quaternion& orientation) { mCol->setOrientation(orientation); }

		void setInvMass(real invmass);
		void setMass(real mass);
		real getInvMass();
		real getMass();

		Matrix4 getTransform() { return mCol->getTransform(); }
		Collider* getCollider() { return mCol; }

	private:

		SphereCollider* mCol;

	};

	
}