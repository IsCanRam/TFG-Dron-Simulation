classdef Quadcopter < handle
    %QUADCOPTER Physical model
    %   {O}: Inertial frame
    %   {B}: Body-quadcopter fixed frame
    
    properties
        % Physical parameters
        g = 9.81; % Gravity acceleration [m^2/s].

        %***************************************************************************************
        % Quadcopter physical description parameters
        %   Symmetrical model with CM to origin of {B}
        %***************************************************************************************
        Mass % Mass of quadcopter [kg].
        L % Arm length [m].
        Inertial (3,3) double = eye(3); % Inertia moment matrix [Nm].
        % Motor dc brushless parameter
        MaxMotorThrust % Maximum torque per motor
        DragMotorCoeff % Drag moment coefficient [Nm/N].
        LiftMotorCoeff % Lift coefficient [Nm/N].      
        motorDistro (3,4) double % Distribution of motors refer to {B}.

        % State-space variables
        % x = [xO; xB]^T
        % Euclidean position and angles vector with respect to {O}. xO = [x, y, z, roll, pitch, yaw]^T
        xO (6,1) double = zeros(6,1);
        % Velocity vector with respect to {B}. xB = [u, v, w, p, q, r]^T
        xB (6,1) double = zeros(6,1);
        numberOfStates = 12;
        numberOfInputs = 4;
    end
    
    methods
        function obj = Quadcopter(paramQuad)
            %QUADCOPTER Construct an instance of this class
            %
            obj.Mass = paramQuad.Mass;
            obj.L = paramQuad.L;
            obj.DragMotorCoeff = paramQuad.DragMotorCoeff;
            obj.MaxMotorThrust = paramQuad.MaxMotorThrust;
            % Symmetrical of the body of quadcopter
            if(isscalar(paramQuad.Inertial))
                obj.Inertial = eye(3)*paramQuad.Inertial; % Symmetrical are distributed.
            else
                obj.Inertial = paramQuad.Inertial; % Either asymmetrical or not distributed.
            end
            % Initial values of states
            if ~isempty(paramQuad.xInit)
                obj.xO = paramQuad.xInit{1};
                obj.xB = paramQuad.xInit{2};
            end
            obj.motorDistro = [0,1,0,-1; -1,0,1,0; 1,-1,1,-1];
        end

        function KinematicsDynamics(obj,dt,motorThrust)
            %QUADCOPTERPHYSICS in state-space representation dx = A*x + B*u
            %   Obj:Quadcopter class.
            %   dt: time-step simulation.
            %   x:  state variable (12,1) = [xO; xB]^T.
            %   motorThrust: Helix thrusts [Nm].
            %
            
            % Forces, moment of inertial and transformations
            motorThrust = reshape(motorThrust,[4,1]); % Guarantee of column vector
            [R, S] = RotationalMatrix(obj);
            % z-axis total thrust transformation {B}->{O}
            TO = R*[0;0;sum(motorThrust)];
            MB = [obj.L;obj.L;obj.DragMotorCoeff].*(obj.motorDistro*motorThrust);
            G  = [0;0;-obj.g]; % Acceleration gravity

            %***************************************************************************************
            % Euler forward solution
            %   Using Kinematic second-order differential equation
            %***************************************************************************************
            % Body frame {B}: velocity states
            sys_LinearAccel = (1/obj.Mass)*(TO) + G;
            centripetalForce = cross(obj.xB(4:6),obj.Inertial*obj.xB(4:6));
            sys_AngularAccel = pinv(obj.Inertial)*(MB - centripetalForce);
            obj.xB = obj.xB + dt*[sys_LinearAccel; sys_AngularAccel];

            % Inertial frame {O}: positional states
            sys_AngularVel = S*obj.xB(4:6);
            obj.xO = obj.xO + dt*[obj.xB(1:3); sys_AngularVel];
        end

        function [x_next] = Update(obj,dt,motorThrust)
            KinematicsDynamics(obj,dt,motorThrust);
            x_next = [obj.xO; obj.xB];
        end

        function [R, S] = RotationalMatrix(obj)
            %ROTATIONALMATRIXES transformation from {B} to {O}
            % Euler: [roll, pitch, yaw].
            %
            Euler = obj.xO(4:6); % Euler angles respect to {O}
            % Rotational ZYX (fixed frame)
            R = [cos(Euler(3))*cos(Euler(2)),  cos(Euler(3))*sin(Euler(2))*sin(Euler(1))-sin(Euler(3))*cos(Euler(1)),  cos(Euler(3))*sin(Euler(2))*cos(Euler(1))+sin(Euler(3))*sin(Euler(1));
                 sin(Euler(3))*cos(Euler(2)),  sin(Euler(3))*sin(Euler(2))*sin(Euler(1))+cos(Euler(3))*cos(Euler(1)),  sin(Euler(3))*sin(Euler(2))*cos(Euler(1))-cos(Euler(3))*sin(Euler(1));
                -sin(Euler(2)),                cos(Euler(2))*sin(Euler(1)),                                            cos(Euler(2))*cos(Euler(1))];
            % pinv(R)
            S = [1, sin(Euler(1))*tan(Euler(2)), cos(Euler(1))*tan(Euler(2));
                 0, cos(Euler(1)),               -sin(Euler(1));
                 0, sin(Euler(1))/cos(Euler(2)), cos(Euler(1))/cos(Euler(2))];
        end

    end
end