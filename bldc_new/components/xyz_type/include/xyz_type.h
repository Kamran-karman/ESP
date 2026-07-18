#ifndef COMPONENTS_XYZ_TYPE_H_
#define COMPONENTS_XYZ_TYPE_H_

#include <stdio.h>

typedef struct {
	uint8_t x;
	uint8_t y;
	uint8_t z;	
} xyz_uint8_t;

typedef struct {
	int x;
	int y;
	int z;	
} xyz_int_t;

typedef struct {
	float x;
	float y;
	float z;	
} xyz_float_t;

#endif /* COMPONENTS_XYZ_TYPE_H_ */