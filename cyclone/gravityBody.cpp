#include "gravityBody.h"

/*

	JACE STEVENSON
	I Wrote this entire file along with the cpp which also has this comment.

*/

namespace cyclone
{
	// 3 different constructors for however the user decides to create their gravity body
	GravityBody::GravityBody()
	{
		Rigidbody* rb = new Rigidbody();
		mCol = new SphereCollider(rb, Matrix4(), 0.5);
	}
	GravityBody::GravityBody(SphereCollider* sphereCol) :mCol(sphereCol)
	{
	}
	GravityBody::GravityBody(Vector3 pos, real radius)
	{
		Rigidbody* rb = new Rigidbody(pos);
		mCol = new SphereCollider(rb, Matrix4(), radius);
	}

	void GravityBody::update()
	{
		mCol->updateInternals();
	}

	void GravityBody::calcGravForce(GravityBody* a, GravityBody* b)
	{
		// get the distance and direction between the two from b to a
		Vector3 diff = a->mCol->getAxis(3) - b->mCol->getAxis(3);
		// get the just the distance
		real dist = diff.magnitude();

		// if its 0 then the objects are ontop of each other in space which shouldn't happen
		// (I need to devide by it though so make sure that doesnt happen)
		if (dist == 0) return;

		Vector3 dir = diff.unit(); // get just the direction of the 

		//to get the force calculate the gravity force each one applies onto the other using
		//the same altered formula used to calculate earths gravity on an object.
		real aMagnitude = a->getMass() * (GRAVCONST * b->getMass()) / (dist*dist);
		real bMagnitude = b->getMass() * (GRAVCONST * a->getMass()) / (dist*dist);

		//apply the forces linearly as gravity doesn't apply rotational forces at all
		a->mCol->getRigidbody()->addForce(-dir * aMagnitude);
		b->mCol->getRigidbody()->addForce(dir * bMagnitude);
	}

	void GravityBody::setInvMass(real invmass) 
	{
		mCol->getRigidbody()->setInvMass(invmass);
	}
	void GravityBody::setMass(real mass)
	{
		mCol->getRigidbody()->setInvMass((mass != 0) ? 1 / mass : 0);
	}
	real GravityBody::getInvMass()
	{
		return mCol->getRigidbody()->getInverseMass();
	}
	real GravityBody::getMass()
	{
		real invmass = mCol->getRigidbody()->getInverseMass();
		return (invmass != 0) ? 1 / invmass : 0;
	}
}