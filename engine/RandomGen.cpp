#include "RandomGen.h"

int RandomGenerator::getRandomInt(int min, int max)
{
	static std::random_device rd;
	static std::mt19937 gen;
	std::uniform_int_distribution<int> result(min, max);
	return result(gen);
}
float RandomGenerator::getRandomFloat(float min, float max)
{
	static std::random_device rd;
	static std::mt19937 gen;
	std::uniform_real_distribution<float> result(min, max);
	return result(gen);
}