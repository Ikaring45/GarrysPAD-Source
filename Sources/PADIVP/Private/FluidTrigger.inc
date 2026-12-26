// Source SDK Copyright(c) Valve Corp. Local import, see LICENSE.
#line 1315 "vphysics/physics_object.cpp"
	IVP_Template_Phantom trigger;
	trigger.manage_intruding_cores = IVP_TRUE; // manage a list of intruded objects
	trigger.manage_sleeping_cores = IVP_TRUE; // don't untouch/touch on sleep/wake
	trigger.dont_check_for_unmoveables = IVP_TRUE;
	trigger.exit_policy_extra_radius = 0.1f; // relatively strict exit check [m]
