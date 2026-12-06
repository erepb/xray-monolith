#ifndef SGI_SHOULDER_H
#define SGI_SHOULDER_H

// As sgi::Shoulder: hemi above knee approaches 1 instead of clipping there, same value and slope at the knee; a knee
// of 1 or more leaves the hemi unchanged.
float sgi_shoulder(float hemi, float knee)
{
	if (hemi <= knee || knee >= 1)
		return hemi;
	float s = 1 - knee;
	return knee + s * (1 - exp(-(hemi - knee) / s));
}

// The hemi sgi_shoulder took to give this one, up to just under 1.
float sgi_shoulder_inverse(float hemi, float knee)
{
	if (hemi <= knee || knee >= 1)
		return hemi;
	float s = 1 - knee;
	return knee - s * log(1 - min((hemi - knee) / s, 0.9999));
}

#endif
