#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import numpy as np
import matplotlib.pyplot as plt


def inverse_motion_model(pose_t_1, pose_t):
    ##STUDENT_CODE:  #TODO Compute rot1,trans and rot2 of the inverse motion model.
    
    # Calculate the translation of the robot.
    trans = np.sqrt(np.square(pose_t[0] - pose_t_1[0]) + np.square (pose_t[1]-pose_t_1[1]) )

    # Calculate the first rotation angle of the robot. 
    rot1 = 0.0 if trans == 0.0 else np.arctan2(pose_t[1] - pose_t_1[1], pose_t[0] - pose_t_1[0]) - pose_t_1[2]

    # To make sure that we calculate the shortest path we need to normalize the results.
    rot1 = (rot1 + np.pi) % (2 * np.pi) - np.pi

    # Calculate the second rotation angle of the robot.
    rot2  = pose_t[2] - pose_t_1 [2] - rot1

    # To make sure that we calculate the shortest path we need to normalize the results.
    rot2 = (rot2 + np.pi) % (2 * np.pi) - np.pi

    ##END_STUDENT_CODE:
    return rot1, trans, rot2

# I edited the name of first parameter from mean to query point  as
# It confused me as we compute the pdf of the zere centerd normal distribution.
def probability_density(query_point, variance):
    variance = max(variance,0.00001) #Avoid division by 0!

    ##STUDENT_CODE:  #TODO Compute normal distribution


    # Compute the numerator of the Probability density at this point. 
    num = np.exp(-0.5 * ( (query_point**2) / variance))

    # Compute the denomenator of the Probability density at this point.
    den  = np.sqrt(2* np.pi * variance )

    # Compute the numerator of the 
    density = num / den

    ##END_STUDENT_CODE
    return density


def motion_model(x_t, x_t_1, u_t, alpha, marginalise_p3=False):

    
    ##STUDENT_CODE:  #TODO Compute p1, p2 and p3!
    
    # Get the translation, the first and the final rotation from the hypothesized final pose 
    hyp_rot1, hyp_trans, hyp_rot2 = inverse_motion_model(x_t_1, x_t)

    # Get the translation, the first  and the final rotation from the odeometry readings.
    odom_rot1 , odom_trans , odom_rot2 = inverse_motion_model(u_t[0] ,u_t[1])


    # Calculate the query point of p1
    p1_query_point = odom_rot1 - hyp_rot1 
    # normalize the query point to make sure the difference angle is the shortest path to avoid getting false
    # probability values
    p1_query_point = (p1_query_point + np.pi) % (2 * np.pi) - np.pi
    # Calculate the standard deviation of p1
    p1_std = alpha[0] * np.abs(odom_rot1)  +  alpha[1] * odom_trans
    # Calculate P1 using probability density function.
    p1 = probability_density(p1_query_point , p1_std **2)

    # Calculate the query point of p2
    p2_query_point = odom_trans - hyp_trans 
    # Calculate the standard deviation of p2
    p2_std = ( alpha[3] * ( np.abs(odom_rot1) + np.abs (odom_rot2) ) )  +  (alpha[2]* odom_trans)
    # Calculate P2 using probability density function.
    p2 = probability_density(p2_query_point , p2_std **2)


    # Calculate the query point of p3
    p3_query_point = odom_rot2 - hyp_rot2
    # Normalize the query point to make sure the difference angle is the shortest path 
    # to avoid getting false probability density value.
    p3_query_point = (p3_query_point + np.pi) % (2 * np.pi) - np.pi 
    # Calculate the standard deviation of p3
    p3_std = alpha[0] * np.abs(odom_rot2)  +  alpha[1] * odom_trans
    # Calculate p3 using probability density function.
    p3 = probability_density(p3_query_point , p3_std **2)


    ##END_STUDENT_CODE 
    if marginalise_p3: 
        return p1 * p2
    else:
        return p1 * p2 * p3


def plot_posterior_belief(x_t_1, u_t, alpha, ret=False, marginalise_p3=False, N_theta = 8):
    size = 150
    gridmap = np.zeros([size, size])
    origin = [np.floor(size/2),np.floor(size/2)]
    res = 0.01

    
    if not marginalise_p3:
        marginalise_p3 = False
        dtheta = 2 * np.pi / N_theta
        

        ##STUDENT_CODE #TODO #3.4 A) Compute gridmap
        # loop on all the grid
        for row in range (size):
            for col in range(size):
                # Convert from the image coordinate to real map coordinate
                x = (col - origin [0]) * res
                y = (origin[1] - row) * res
                # Loop on all possible orientations at this position 
                for i in range (N_theta): 
                    theta = (-1 * np.pi) +  (i * dtheta)
                    # Compute the pose to pass it to the motion_model
                    x_t = [x,y,theta]
                    gridmap[row ,col]  += motion_model(x_t, x_t_1, u_t, alpha, marginalise_p3)
        ##END_STUDENT_CODE 

    else:
        marginalise_p3 = True
        ##STUDENT_CODE #TODO #3.4 B) Use Marginalised motion_model marginalise_p3=True and pass to motion_model!
                # loop on all the grid
        for row in range (size):
            for col in range(size):
                # Convert from the image coordinate to real map coordinate
                x = (col - origin [0]) *res
                y = (origin[1] - row) * res
                # Compute the pose to pass it to the motion_model
                x_t = [x,y,x_t_1[2]]
                gridmap[row ,col]  = motion_model(x_t, x_t_1, u_t, alpha, marginalise_p3)


        ##END_STUDENT_CODE 

    if ret:
        return gridmap
    
    # Normalize
    assert np.sum(gridmap)!=0, "Sum over gridmap is zero! - Error or no implementation!"
    gridmap = gridmap/np.sum(gridmap)
    plt.imshow(1-gridmap, cmap="gray", extent=[-res*(size - origin[0]), res*(size - origin[0]), -res*(size - origin[1]), res*(size - origin[1])])
    plt.show()

def evaluate_sample_odometry(alpha, pose_0, odom, ret=False):
    plot_lims = [(0,6),(2.5,6.5)]

    # get ground truth poses
    gt_poses = [pose_0]
    last_pose = pose_0
    for odom_idx in range(len(odom) - 1):

        ##STUDENT_CODE #TODO: compute xt, yt, theta_t from odometry

        # Get the translation, the first rotation, and the second rotation from the inverse model. 
        rot1, trans, rot2 = inverse_motion_model(odom[odom_idx], odom [odom_idx + 1]) 
        # Get the new x position
        x_t = last_pose[0] + trans * np.cos(last_pose[2] + rot1)
        # Get the new y position 
        y_t = last_pose[1] + trans * np.sin(last_pose[2] + rot1)
        # Get the new orientation of the robot
        theta_t = last_pose[2] + rot1 + rot2
        ##END_STUDENT_CODE
        current_pose = [x_t, y_t, theta_t]
        gt_poses.append(current_pose)
        last_pose = current_pose

    gt_poses = np.array(gt_poses)
   
    # draw samples incrementally
    current_pose = pose_0
    estimated_poses = [pose_0]
    samples_for_plot = []

    num_samples = 1000
    samples = np.zeros((num_samples, 3))
    samples[:, 0] = pose_0[0]
    samples[:, 1] = pose_0[1]
    samples[:, 2] = pose_0[2]

    for odom_idx in range(len(odom) - 1):
        # calculate the new samples

        ##STUDENT_CODE # TODO: update all samples and the current_pose
        for i in range (num_samples):
             samples [i] = sample_motion_model(samples[i] , np.array ([ odom[odom_idx] ,odom[odom_idx+1] ] ), alpha)
        
        
        # Estimate the current pose by using the mean of all the samples  
        estimated_x = np.mean(samples[:,0]) 
        estimated_y = np.mean(samples[:,1])
        estimated_theta =  np.arctan2 (np.sum(np.sin(samples[:, 2])), np.sum(np.cos(samples[:, 2])))
        current_pose = [estimated_x ,estimated_y,estimated_theta] 
            


        ##END_STUDENT_CODE
        estimated_poses.append(current_pose)
        samples_for_plot.append(np.copy(samples))


    estimated_poses = np.array(estimated_poses)
    if ret:
        return gt_poses, estimated_poses

    print("estimated_poses: ", estimated_poses)

    #plot all samples, simga elipse and estimated and gt poses
    for idx, samples in enumerate(samples_for_plot):
        sc = plt.scatter(samples[:, 0], samples[:, 1],marker='.')
        color = sc.get_facecolor()[0]
        ax = plt.gca()
        confidence_ellipse(samples[:, 0], samples[:, 1], ax, edgecolor=color,n_std=2)
        plt.scatter(estimated_poses[idx+1, 0], estimated_poses[idx+1 ,1], marker='D',color=color,edgecolor='black')
        plt.scatter(gt_poses[idx+1, 0], gt_poses[idx+1, 1], marker='*',color=color,edgecolor='black', )

    plt.scatter(estimated_poses[0, 0], estimated_poses[0 ,1], marker='D',color='black',edgecolor='black',label="Estimated Pose")
    plt.scatter(gt_poses[0, 0], gt_poses[0, 1], marker='*',color='black',edgecolor='black',label="Ground Truth Pose")    
    plt.plot(0,0,label="2-Sigma Ellipse ~95.45%",color="black",lw=0.5)
        
    plt.xlim(plot_lims[0])
    plt.ylim(plot_lims[1])
    plt.legend()
    plt.show()

def plot_sample_motion_model(pose_t_1, u_t, alpha):
    num_samples = 1000
    samples = np.zeros((num_samples, 3))
    samples[:, 0] = pose_t_1[0]
    samples[:, 1] = pose_t_1[1]
    samples[:, 2] = pose_t_1[2]

    for i in range(num_samples):
        samples[i] = sample_motion_model(samples[i], u_t, alpha)

    plt.figure()
    plt.plot(samples[:,0], samples[:,1], '.')
    plt.axis('equal')
    plt.show()

def get_sample(std): 
    #Irwin–Hall -> Using Central Limit Theorem to generate cheap normal distributed samples. 
    tot = 0
    for i in range(12):
        tot += np.random.uniform(-std,std)
    
    return 0.5*tot


def sample_motion_model(pose_t_1, u_t, alpha):
    ##STUDENT_CODE #TODO Compute x_t, y_t and theta_t
    rot1, trans, rot2 = inverse_motion_model(u_t[0],u_t[1])

    # Calculate the new input values including the noise sampling.
    Srot1  = rot1 +  get_sample(alpha[0] * np.abs(rot1)  + alpha[1] * trans )
    Strans = trans + get_sample(alpha[2] * trans + alpha[3] * (  np.abs(rot1) + np.abs(rot2)  ) )
    Srot2  = rot2 +  get_sample(alpha [0] * np.abs(rot2) + alpha[1] * trans)

    # Calculate the new pose of the robot based on the new inputs 
    x_t = pose_t_1[0] + Strans * np.cos(pose_t_1[2] + Srot1)
    y_t = pose_t_1[1] + Strans * np.sin(pose_t_1[2] + Srot1)
    theta_t = pose_t_1[2] + Srot1 + Srot2
    theta_t = (theta_t + np.pi) % (2 * np.pi) - np.pi

    ##END_STUDENT_CODE
    return x_t, y_t, theta_t



from matplotlib.patches import Ellipse
import matplotlib.transforms as transforms
#https://matplotlib.org/stable/gallery/statistics/confidence_ellipse.html
def confidence_ellipse(x, y, ax, n_std=3.0, facecolor='none', **kwargs):
    """
    Create a plot of the covariance confidence ellipse of *x* and *y*.

    Parameters
    ----------
    x, y : array-like, shape (n, )
        Input data.

    ax : matplotlib.axes.Axes
        The Axes object to draw the ellipse into.

    n_std : float
        The number of standard deviations to determine the ellipse's radiuses.

    **kwargs
        Forwarded to `~matplotlib.patches.Ellipse`

    Returns
    -------
    matplotlib.patches.Ellipse
    """
    if x.size != y.size:
        raise ValueError("x and y must be the same size")

    cov = np.cov(x, y)
    pearson = cov[0, 1]/np.sqrt(cov[0, 0] * cov[1, 1])
    # Using a special case to obtain the eigenvalues of this
    # two-dimensional dataset.
    ell_radius_x = np.sqrt(1 + pearson)
    ell_radius_y = np.sqrt(1 - pearson)
    ellipse = Ellipse((0, 0), width=ell_radius_x * 2, height=ell_radius_y * 2,
                      facecolor=facecolor, **kwargs)

    # Calculating the standard deviation of x from
    # the squareroot of the variance and multiplying
    # with the given number of standard deviations.
    scale_x = np.sqrt(cov[0, 0]) * n_std
    mean_x = np.mean(x)

    # calculating the standard deviation of y ...
    scale_y = np.sqrt(cov[1, 1]) * n_std
    mean_y = np.mean(y)

    transf = transforms.Affine2D() \
        .rotate_deg(45) \
        .scale(scale_x, scale_y) \
        .translate(mean_x, mean_y)

    ellipse.set_transform(transf + ax.transData)
    return ax.add_patch(ellipse)