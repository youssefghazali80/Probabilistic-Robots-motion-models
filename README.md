# Mobile Robotics Exercise 3: Odometry Motion Models

This repository contains the Python implementation for Exercise 3 of the Mobile Robotics Planning and Control course. The project focuses on probabilistic motion modeling, specifically implementing and evaluating **Odometry-based Motion Models**.

## 📌 Project Overview

The goal of this assignment is to understand how robots estimate their position under uncertainty. The code implements:
1.  **Inverse Motion Model:** Recovering relative motion ($\delta_{rot1}, \delta_{trans}, \delta_{rot2}$) from odometry readings.
2.  **Probabilistic Motion Model:** Calculating the likelihood $p(x_t | u_t, x_{t-1})$ of a robot's position given noisy controls.
3.  **Posterior Belief Visualization:** Generating a 2D probability grid map (the "banana distribution").
4.  **Sample-based Motion Model:** Implementing a Particle Filter approach to approximate the robot's pose distribution.

## 📂 File Structure

* `ex3.py`: The main script containing all function implementations.
    * `inverse_motion_model(...)`: Decomposes odometry into relative steps.
    * `probability_density(...)`: Helper function for Gaussian probability.
    * `motion_model(...)`: Calculates $p(x_t | u_t, x_{t-1})$.
    * `plot_posterior_belief(...)`: Visualizes the probability grid.
    * `evaluate_sample_odometry(...)`: Compares Ground Truth vs. Particle Filter estimation.

## 🛠 Dependencies

* Python 3.x
* NumPy
* Matplotlib

## 🚀 How to Run

Execute the main script to generate the visualizations:

```bash
python3 ex3.py
