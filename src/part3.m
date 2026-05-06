%% GENERATE MATCHING GRF (Based on your Kinematics Script)
clear; clc;
import org.opensim.modeling.*

% --- INPUTS ---
% We need your working motion file to match the time stamps exactly
motionFile = 'Subject01_Walk_Kinematics_SWAPPED.sto';
% We need the raw data to generate the forces
load('Joint_Kinematics1.mat'); 
load('Forces1.mat');
load('Center_of_Pressure1.mat');

fprintf('Reading Master Motion File: %s...\n', motionFile);
try
    kTable = TimeSeriesTable(motionFile);
    kTimeCol = kTable.getIndependentColumn(); 
    nRowsTarget = kTable.getNumRows();
catch
    error('Could not load the Motion file! Make sure it is in this folder.');
end

% Extract Raw Data
kRaw = Joint_Kinematics{1}{1}; 
fRaw = Forces{1}{1};           
cRaw = Center_of_Pressure{1}{1};

%% 1. REPLICATE YOUR LOGIC (Exact Copy of Steps 2, 3, 4)
% We must calculate the exact same shift you applied to the robot.

% SCALE
if max(abs(kRaw.pelvis_position_ty)) > 3.0 
    scale = 0.001; 
else
    scale = 1.0;
end

% AXIS SWAP LOGIC
rangeX = max(kRaw.pelvis_position_tx) - min(kRaw.pelvis_position_tx);
rangeZ = max(kRaw.pelvis_position_tz) - min(kRaw.pelvis_position_tz);

SWAP_AXES = false;
if rangeZ > rangeX
    SWAP_AXES = true;
    fprintf('Logic Match: Swapping X and Z (Z is Forward).\n');
    % Calculate the starting positions (Forward and Lateral)
    start_val_forward = kRaw.pelvis_position_tz(1) * scale;
    start_val_side    = kRaw.pelvis_position_tx(1) * scale;
else
    fprintf('Logic Match: Normal Axis (X is Forward).\n');
    start_val_forward = kRaw.pelvis_position_tx(1) * scale;
    start_val_side    = kRaw.pelvis_position_tz(1) * scale;
end

% OFFSETS (From Step 4 of your code)
% You shifted the robot so it starts at 0. We must shift the force plates too.
offsetX = 0 - start_val_forward; 
offsetZ = 0 - start_val_side; 

fprintf('Applying Offsets -> Forward: %.4f, Side: %.4f\n', offsetX, offsetZ);

%% 2. PROCESS FORCE DATA
Fr = fRaw.All_r; Pr = cRaw.All_r;
Fl = fRaw.All_l; Pl = cRaw.All_l;

rawRows = size(Fr, 1);
temp_output = zeros(rawRows, 18); % 18 columns for OpenSim

for i = 1:rawRows
    % --- RIGHT FOOT ---
    if SWAP_AXES
        % Swap Forces (Fx <-> Fz) and Moments (Mx <-> Mz)
        fv = [Fr(i,3), Fr(i,2), Fr(i,1)]; 
        tq = [Fr(i,6), Fr(i,5), Fr(i,4)]; 
        % Swap COP (Px <-> Pz) AND Apply Offset
        cp = [(Pr(i,3)*scale)+offsetX, (Pr(i,2)*scale), (Pr(i,1)*scale)+offsetZ];
    else
        fv = [Fr(i,1), Fr(i,2), Fr(i,3)];
        tq = [Fr(i,4), Fr(i,5), Fr(i,6)];
        cp = [(Pr(i,1)*scale)+offsetX, (Pr(i,2)*scale), (Pr(i,3)*scale)+offsetZ];
    end
    
    % NOISE FILTER: If Total Force < 40N, set to 0 (Fixes flickering)
    if norm(fv) < 40
        fv = [0 0 0]; tq = [0 0 0]; cp = [0 0 0];
    end
    
    % Store Right (Cols 1-9)
    temp_output(i, 1:3) = fv;
    temp_output(i, 4:6) = cp;
    temp_output(i, 7:9) = tq;
    
    % --- LEFT FOOT ---
    if SWAP_AXES
        fv = [Fl(i,3), Fl(i,2), Fl(i,1)];
        tq = [Fl(i,6), Fl(i,5), Fl(i,4)];
        cp = [(Pl(i,3)*scale)+offsetX, (Pl(i,2)*scale), (Pl(i,1)*scale)+offsetZ];
    else
        fv = [Fl(i,1), Fl(i,2), Fl(i,3)];
        tq = [Fl(i,4), Fl(i,5), Fl(i,6)];
        cp = [(Pl(i,1)*scale)+offsetX, (Pl(i,2)*scale), (Pl(i,3)*scale)+offsetZ];
    end
    
    % NOISE FILTER
    if norm(fv) < 40
        fv = [0 0 0]; tq = [0 0 0]; cp = [0 0 0];
    end
    
    % Store Left (Cols 10-18)
    temp_output(i, 10:12) = fv;
    temp_output(i, 13:15) = cp;
    temp_output(i, 16:18) = tq;
end

%% 3. TIME SYNC (The Fix for Freezing)
% Interpolate Force Data to match the Motion File Time exactly.
fprintf('Syncing Forces to Motion Time...\n');

rawTime = (0:rawRows-1)' / 200; % Time of raw forces

% Get target time vector from your working Motion File
targetTime = zeros(nRowsTarget, 1);
for i = 0:nRowsTarget-1
    targetTime(i+1) = kTimeCol.get(i);
end

% Interpolate
final_data = interp1(rawTime, temp_output, targetTime, 'linear', 0);

%% 4. WRITE THE .MOT FILE
outTable = TimeSeriesTable();
headers = { ...
    'ground_force_r_vx', 'ground_force_r_vy', 'ground_force_r_vz', ...
    'ground_force_r_px', 'ground_force_r_py', 'ground_force_r_pz', ...
    'ground_torque_r_x', 'ground_torque_r_y', 'ground_torque_r_z', ...
    'ground_force_l_vx', 'ground_force_l_vy', 'ground_force_l_vz', ...
    'ground_force_l_px', 'ground_force_l_py', 'ground_force_l_pz', ...
    'ground_torque_l_x', 'ground_torque_l_y', 'ground_torque_l_z' };

labels = StdVectorString();
for i = 1:length(headers), labels.add(headers{i}); end
outTable.setColumnLabels(labels);

rowVec = RowVector(18, 0);
for i = 1:nRowsTarget
    for j = 1:18
        rowVec.set(j-1, final_data(i,j));
    end
    outTable.appendRow(targetTime(i), rowVec);
end

finalName = 'Subject01_GRF_Perfect.mot';
STOFileAdapter.write(outTable, finalName);
fprintf('SUCCESS! Created: %s\n', finalName);