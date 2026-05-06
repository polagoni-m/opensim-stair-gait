%% ADD VISUAL STAIRS TO OPENSIM MODEL (Fixed)
clear; clc;
import org.opensim.modeling.*;

% 1. SETTINGS (Tweak these to match your motion)
originalModel = 'models/gait2392/gait2392_simbody.osim';
stepHeight    = 0.17;  % 17 cm height
stepDepth     = 0.28;  % 28 cm depth
stepWidth     = 1.0;   % 1 meter wide
numSteps      = 15;    % How many steps?

% OFFSET (Adjust these if the foot clips through the step)
start_X_Offset = 0.3;  
start_Y_Offset = 0.0;  

% 2. LOAD MODEL
if ~exist(originalModel, 'file')
    error('Cannot find model file: %s', originalModel);
end
model = Model(originalModel);
ground = model.getGround();

% 3. BUILD STAIRS
fprintf('Building %d steps...\n', numSteps);

for i = 1:numSteps
    % Create name
    stepName = ['Step_' num2str(i)];
    
    % Create Brick Geometry (Half-Lengths)
    brickGeom = Brick(Vec3(stepDepth/2, stepHeight/2, stepWidth/2));
    brickGeom.setName([stepName '_geom']);
    brickGeom.setColor(Vec3(0.6, 0.6, 0.6)); 
    
    % Calculate Position
    posX = start_X_Offset + (i-1)*stepDepth + (stepDepth/2);
    posY = start_Y_Offset + (i-1)*stepHeight + (stepHeight/2);
    posZ = 0; 
    
    % *** THE FIX: Use Constructor for Translation ***
    % This creates a Transform located at x,y,z with no rotation
    location = Vec3(posX, posY, posZ);
    transform = Transform(location);
    
    % Add Frame to Ground
    stepFrame = PhysicalOffsetFrame();
    stepFrame.setName(stepName);
    stepFrame.setParentFrame(ground);
    stepFrame.setOffsetTransform(transform);
    
    % Attach Geometry
    stepFrame.attachGeometry(brickGeom);
    
    % Add to Model
    model.addComponent(stepFrame);
end

% 4. SAVE
finalName = 'gait2392_With_Stairs.osim';
model.finalizeConnections();
model.print(finalName);

fprintf('SUCCESS! Created visual model: %s\n', finalName);
fprintf('1. Open OpenSim.\n');
fprintf('2. Load Model: %s\n', finalName);
fprintf('3. Load your Motion (.sto) and Forces (.mot).\n');