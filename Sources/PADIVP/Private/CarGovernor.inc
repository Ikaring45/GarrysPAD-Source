// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 1252 "vphysics/physics_vehicle.cpp"
	// Get the speed of the vehicle.
    float flAbsSpeed = fabs( m_currentState.speed );

	// Speed governor
	if ( IsPC() )
	{
		float maxSpeed = torqueBoost ? m_vehicleData.engine.boostMaxSpeed : m_vehicleData.engine.maxSpeed;
		maxSpeed = max(1.f,maxSpeed);	// make sure this is non-zero before the divide
		if ( (throttle > 0) && (flAbsSpeed > maxSpeed) )
		{
			float frac = flAbsSpeed / maxSpeed;
			if ( frac > m_vehicleData.engine.autobrakeSpeedGain )
			{
				throttle = 0;
				brake_val = (frac - 1.0f) * m_vehicleData.engine.autobrakeSpeedFactor;
				if ( m_currentState.wheelsInContact == 0 )
				{
					brake_val = 0;
				}
			}
			throttle *= 0.1f;
		}
	}
	else	// consoles
	{
		if ( ( throttle > 0 ) && ( ( !torqueBoost && flAbsSpeed > (m_vehicleData.engine.maxSpeed * throttle) ) || 
			( torqueBoost && flAbsSpeed > m_vehicleData.engine.boostMaxSpeed) ) )
		{
			throttle *= 0.1f;
		}
	}

	// Check for reverse - both of these "governors" or horrible and need to be redone before we ship!
	if ( ( throttle < 0 ) && ( !torqueBoost && ( flAbsSpeed > m_vehicleData.engine.maxRevSpeed ) ) )
	{
		throttle *= 0.1f;
	}
