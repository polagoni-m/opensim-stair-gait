%% 1. SETUP AND LOAD
clear; clc;
load('Joint_Kinematics1.mat'); 
load('Forces1.mat');
load('Center_of_Pressure1.mat');

kData = Joint_Kinematics{1}{1}; 
fData = Forces{1}{1};           
cData = Center_of_Pressure{1}{1};

nRows = size(fData.All_r, 1);
time = (0:nRows-1)' / 200;

%% 2. RE-CALCULATE OFFSETS
if max(abs(kData.pelvis_position_ty)) > 3.0 
    scale = 0.001; 
else
    scale = 1.0;
end

% Detect Axis Swap
rangeX = max(kData.pelvis_position_tx) - min(kData.pelvis_position_tx);
rangeZ = max(kData.pelvis_position_tz) - min(kData.pelvis_position_tz);

SWAP_AXES = false;
if rangeZ > rangeX
    SWAP_AXES = true;
    start_val_forward = kData.pelvis_position_tz(1) * scale;
    start_val_side    = kData.pelvis_position_tx(1) * scale;
else
    start_val_forward = kData.pelvis_position_tx(1) * scale;
    start_val_side    = kData.pelvis_position_tz(1) * scale;
end

offsetX = 0 - start_val_forward; 
offsetZ = 0 - start_val_side;    

fprintf('Applying AGGRESSIVE Filter (< 50N) and Syncing...\n');

%% 3. PROCESS DATA WITH STRONG FILTER
Fr = fData.All_r; Pr = cData.All_r;
Fl = fData.All_l; Pl = cData.All_l;

% Initialize Output Arrays
R_out = zeros(nRows, 9); % [vx, vy, vz, px, py, pz, tx, ty, tz]
L_out = zeros(nRows, 9);

for i = 1:nRows
    % --- RIGHT FOOT ---
    if SWAP_AXES
        fv = [Fr(i,3), Fr(i,2), Fr(i,1)]; 
        tq = [Fr(i,6), Fr(i,5), Fr(i,4)]; 
        cp = [(Pr(i,3)*scale)+offsetX, (Pr(i,2)*scale), (Pr(i,1)*scale)+offsetZ];
    else
        fv = [Fr(i,1), Fr(i,2), Fr(i,3)];
        tq = [Fr(i,4), Fr(i,5), Fr(i,6)];
        cp = [(Pr(i,1)*scale)+offsetX, (Pr(i,2)*scale), (Pr(i,3)*scale)+offsetZ];
    end
    
    % AGGRESSIVE FILTER: Check Total Magnitude
    % If total force is < 50 Newtons, kill it.
    if norm(fv) < 50
        fv = [0, 0, 0];
        tq = [0, 0, 0];
        cp = [0, 0, 0]; 
    else
        % Safety Clamp: If COP is > 2 meters away, it's a math error. Kill it.
        if abs(cp(1)) > 5 || abs(cp(3)) > 5
             fv = [0, 0, 0]; tq = [0, 0, 0]; cp = [0, 0, 0];
        end
    end
    R_out(i,:) = [fv, cp, tq];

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
    
    % AGGRESSIVE FILTER
    if norm(fv) < 50
        fv = [0, 0, 0];
        tq = [0, 0, 0];
        cp = [0, 0, 0];
    else
        if abs(cp(1)) > 5 || abs(cp(3)) > 5
             fv = [0, 0, 0]; tq = [0, 0, 0]; cp = [0, 0, 0];
        end
    end
    L_out(i,:) = [fv, cp, tq];
end

%% 4. CREATE FILE
import org.opensim.modeling.*
table = TimeSeriesTable();
headers = { ...
    'ground_force_r_vx', 'ground_force_r_vy', 'ground_force_r_vz', ...
    'ground_force_r_px', 'ground_force_r_py', 'ground_force_r_pz', ...
    'ground_torque_r_x', 'ground_torque_r_y', 'ground_torque_r_z', ...
    'ground_force_l_vx', 'ground_force_l_vy', 'ground_force_l_vz', ...
    'ground_force_l_px', 'ground_force_l_py', 'ground_force_l_pz', ...
    'ground_torque_l_x', 'ground_torque_l_y', 'ground_torque_l_z' };

labels = StdVectorString();
for i = 1:length(headers), labels.add(headers{i}); end
table.setColumnLabels(labels);

rowVec = RowVector(length(headers), 0);
for i = 1:nRows
    data = [R_out(i,:), L_out(i,:)];
    for j = 0:length(data)-1
        rowVec.set(j, data(j+1));
    end
    table.appendRow(time(i), rowVec);
end

outputFile = 'Subject01_GRF_READY.mot'; 
STOFileAdapter.write(table, outputFile);
fprintf('Success! Created AGGRESSIVE FILTER file: %s\n', outputFile);