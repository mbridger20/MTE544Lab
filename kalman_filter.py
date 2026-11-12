

import numpy as np



# TODO Part 3: Comment the code explaining each part
class kalman_filter:
    
    # TODO Part 3: Initialize the covariances and the states    
    def __init__(self, P,Q,R, x, dt):

        #setting values given within init
        self.P=P
        self.Q=Q
        self.R=R
        self.x=x
        self.dt = dt
        
    # TODO Part 3: Replace the matrices with Jacobians where needed        
    def predict(self):

        #setting jacobians using given functions
        self.A = self.jacobian_A()
        self.C = self.jacobian_H()
        # x = f(x, u)
        self.motion_model()
        # P = A*P*A' + Q 
        self.P= np.dot( np.dot(self.A, self.P), self.A.T) + self.Q

    # TODO Part 3: Calculate the Kalman gain and correct your estimates
    def update(self, z):
        #innovation covariance S (uncertainty of the predicted measurement)
        S = np.dot(np.dot(self.C, self.P), self.C.T) + self.R
        #kalman gain (how much to trust the measurement vs the prediction)
        #large gain (follow sensors); small gain (follow model)

        kalman_gain= np.dot(np.dot(self.P, self.C.T), np.linalg.inv(S))

        # residual (actual minus predicted measurement)
        y_bar = z - self.measurement_model()
        # corrected state
        self.x= self.x + np.dot(kalman_gain, y_bar)
        
        
        #corrected covariance (uncertainty shrinks after using measurment)
        self.P= np.dot(np.eye(self.A.shape[0]) - np.dot(kalman_gain, self.C), self.P)
        
    
    # TODO Part 3: Implement here the measurement model
    def measurement_model(self):
        x, y, th, w, v, vdot = self.x
        return np.array([
            v,# v : odom linear velocity
            w,# w: odom angular velocity 
            vdot, # ax : IMU forward (tangential) acceleration = dv/dt
            v*w, # ay : IMU lateral (centripetal) acceleration = v * w
        ])
        
    # TODO Part 3: Impelment the motion model (state-transition matrice)
    def motion_model(self):
        
        x, y, th, w, v, vdot = self.x
        dt = self.dt
        
        self.x = np.array([
            #predicts what the sensors should read given the current state
            x + v * np.cos(th) * dt, #x integrates forward speed along heading
            y + v * np.sin(th) * dt, #y integrates forward speed along heading
            th + w * dt,
            w,
            v  + vdot*dt,
            vdot,
        ])
        


    
    def jacobian_A(self):
        x, y, th, w, v, vdot = self.x
        dt = self.dt
        # A = df/dx (6x6), partial derivatives of the motion model with respect to each state
        return np.array([
            #x, y,               th, w,             v, vdot
            [1, 0,              -v*np.sin(th)*dt, 0,          np.cos(th)*dt,  0], # d(x_next)
            [0, 1,               v*np.cos(th)*dt, 0,          np.sin(th)*dt,  0],  # d(y_next)
            [0, 0,                1, dt,           0,  0],
            [0, 0,                0, 1,            0,  0],
            [0, 0,                0, 0,            1,  dt],
            [0, 0,                0, 0,            0,  1 ]
        ])
    
    
    # TODO Part 3: Implement here the jacobian of the H matrix (measurements)    
    def jacobian_H(self):
        x, y, th, w, v, vdot=self.x
        # C = dh/dx (4x6), partial derivatives of the measurement model with respect to each state
        return np.array([
            #x, y,th, w, v,vdot
            [0,0,0  , 0, 1, 0], # v
            [0,0,0  , 1, 0, 0], # w
            [0,0,0  , 0, 0, 1], # ax
            [0,0,0  , v, w, 0], # ay = v*w -> d/dw = v, d/dv = w
        ])
        
    # TODO Part 3: return the states here    
    def get_states(self):
        # current estimate (x, y, th, w, v, vdot)
        # need this function for getting states outside of this class
        return self.x
