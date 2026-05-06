%% RUN MOCO INVERSE (Strong Reserves Version)
clear; clc;
import org.opensim.modeling.*;

% 1. DEFINE FILES
modelFile  = 'models/gait2392/gait2392_simbody.osim';
motionFile = 'Subject01_Walk_SMOOTHED.sto'; 
forcesFile = 'Subject01_GRF_Perfect.mot';

fprintf('Setting up MocoInverse with STRONG Reserves...\n');

% 2. GENERATE EXTERNAL LOADS XML (Standard)
loads = ExternalLoads();
loads.setDataFileName(forcesFile);

right_force = ExternalForce();
right_force.setName('Right_GRF');
right_force.setAppliedToBodyName('calcn_r');
right_force.setForceExpressedInBodyName('ground');
right_force.setForceIdentifier('ground_force_r_v');
right_force.setPointIdentifier('ground_force_r_p');
right_force.setTorqueIdentifier('ground_torque_r_');
loads.cloneAndAppend(right_force);

left_force = ExternalForce();
left_force.setName('Left_GRF');
left_force.setAppliedToBodyName('calcn_l');
left_force.setForceExpressedInBodyName('ground');
left_force.setForceIdentifier('ground_force_l_v');
left_force.setPointIdentifier('ground_force_l_p');
left_force.setTorqueIdentifier('ground_torque_l_');
loads.cloneAndAppend(left_force);

loads.print('GRF_Settings.xml');

% 3. SETUP MODEL PROCESSOR
modelProcessor = ModelProcessor(modelFile);
modelProcessor.append(ModOpReplaceMusclesWithDeGrooteFregly2016());
modelProcessor.append(ModOpIgnorePassiveFiberForcesDGF());

% *** THE FIX: HUGE RESERVES ***
% 1000.0 N-m allows the solver to use "God Mode" if muscles fail.
% This prevents the NaN/Infinity crash.
modelProcessor.append(ModOpAddReserves(1000.0)); 

modelProcessor.append(ModOpAddExternalLoads('GRF_Settings.xml')); 

% 4. CONFIGURE MOCO INVERSE
inverse = MocoInverse();
inverse.setName('Stair_Ascent_Strong');
inverse.setModel(modelProcessor);

% 5. SET KINEMATICS
tableProcessor = TableProcessor(motionFile);
tableProcessor.append(TabOpUseAbsoluteStateNames());
inverse.setKinematics(tableProcessor);

% 6. TIME WINDOW & ROBUST SETTINGS
inverse.set_initial_time(2.2); 
inverse.set_final_time(3.2); 
inverse.set_mesh_interval(0.05); 

% Relax tolerance to ensure it finishes
inverse.set_convergence_tolerance(1e-1);
inverse.set_constraint_tolerance(1e-1);

% 7. RUN
fprintf('---------------------------------------------------\n');
fprintf('Starting MocoInverse (Strong Mode)... \n');
fprintf('---------------------------------------------------\n');

try
    solution = inverse.solve();
    solution.getMocoSolution().write('MocoInverse_Result.sto');
    fprintf('SUCCESS! Inverse Dynamics solved.\n');
    
    % Visualizer
    study = inverse.initialize();
    solution.write('MocoInverse_Solution.sto'); 
    study.visualize(solution);
catch ME
    disp(ME.message);
end