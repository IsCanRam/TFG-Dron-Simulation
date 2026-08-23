classdef ControllerPID < handle
    %CONTROLLERPID Summary of this class goes here
    %   Detailed explanation goes here
    
    properties
        % Controller PID gains
        Position = struct('kp',0,'ki',0,'kd',0,'iLim',0);
        Altitude = struct('kp',0,'ki',0,'kd',0,'iLim',0);
        Roll = struct('kp',0,'ki',0,'kd',0,'iLim',0);
        Pitch= struct('kp',0,'ki',0,'kd',0,'iLim',0);
        Yaw = struct('kp',0,'ki',0,'kd',0,'iLim',0);

        % Error vector and memory controller variables
        error  (6,1) double = zeros(6,1);
        memPID (6,2) double = zeros(6,2);

        % output signal
        u (6,1) double = zeros(6,1);
    end
    
    methods
        function obj = ControllerPID(paramCntrl)
            %CONTROLLERPID
            %   
            obj.Position = paramCntrl.Position;
            obj.Altitude = paramCntrl.Altitude;
            obj.Roll = paramCntrl.Roll;
            obj.Pitch = paramCntrl.Pitch;
            obj.Yaw = paramCntrl.Yaw;
        end

        function MotorThrust = Compute(obj, dt, x, reference,Quadcopter)
            %MotorThurst
            %   
            %   dt: time-step simulation.
            %   x:  state variable (6,1) = [xO]^T.
            %   reference: desired {O} state values (6,1) = [xO_ref]^T.
            %   motorThrust: Helix thrusts [Nm].
            %
            
            % Error vector e(t) = [errX,errY,errZ,errRoll,errPitch,errYaw]^T
            obj.error = reference - x(1:6);

            % % Position control [x,y](t) - frame {O}
            computePID2(obj, dt, x, "Position", 1);
            computePID2(obj, dt, x, "Position", 2);
            obj.error(5) = max(min(obj.u(1),deg2rad(15)),-deg2rad(15))-x(5);
            obj.error(4) = max(min(-obj.u(2),deg2rad(15)),-deg2rad(15))-x(4);


            % Altitude control z(t) - frame {O}
            computePID2(obj, dt, x, "Altitude", 3);

            % Angular control - {B} frame
            % Roll, Pitch, Yaw
            computePID(obj, dt, "Roll", 4);
            computePID(obj, dt, "Pitch", 5);
            computePID(obj, dt, "Yaw", 6);

            % Motor mixing
            TotalThrust = (1/4)*(obj.u(3) + Quadcopter.Mass*Quadcopter.g)*(cos(x(4))*cos(x(5)));
            Torque = (1/4)*obj.u(4:6).*[1/Quadcopter.L; 1/Quadcopter.L; 1/Quadcopter.DragMotorCoeff];
            MotorThrust = [1,0,-2,1; 1,2,0,-1; 1,0,-1,1; 1,1,0,-1;]...
                          *[TotalThrust; reshape(Torque,[3,1])];
            MotorThrust = max(min(MotorThrust, Quadcopter.MaxMotorThrust),0);

        end

        function computePID(obj, dt, paramPID, pos)
            % Theoretical PID implementation
            P = obj.(paramPID).kp*obj.error(pos); % Proportional term
            I = obj.memPID(pos,1) + obj.(paramPID).ki*obj.error(pos)*dt; % Integer term
            I = max(min(I,obj.(paramPID).iLim),-obj.(paramPID).iLim); % Anti-wind up
            D = obj.(paramPID).kd*(obj.error(pos)-obj.memPID(pos,2))/dt; % Derivative term
            obj.u(pos) = P + I + D;
            obj.memPID(pos,:) = [I, obj.error(pos)];
        end

        function computePID2(obj, dt, x, paramPID, pos)
            % PID implementation with velocity measurement for derivative-term calculation
            P = obj.(paramPID).kp*obj.error(pos); % Proportional term
            I = obj.memPID(pos,1) + obj.(paramPID).ki*obj.error(pos)*dt; % Integer term
            I = max(min(I,obj.(paramPID).iLim),-obj.(paramPID).iLim); % Anti-wind up
            D = -obj.(paramPID).kd*(x(pos+6)); % Derivative term
            obj.u(pos) = P + I + D;
            obj.memPID(pos,:) = [I, obj.error(pos)];
        end
    end
end

    