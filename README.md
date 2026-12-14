# Probabilistic Odometry Motion Models

Python and Jupyter Notebook implementation of Exercise 3 from Mobile Robotics Planning and Control, exploring how odometry uncertainty affects the estimated planar robot pose $[x,y,\theta]$.

## Concepts

| Method | Implementation |
| --- | --- |
| Inverse odometry model | `inverse_motion_model`: decompose two odometry poses into first rotation, translation and second rotation. |
| Probabilistic pose likelihood | `probability_density`, `motion_model`: Gaussian likelihoods for the motion components; optional marginalization of the last rotation. |
| Spatial probability visualization | `plot_posterior_belief`: evaluate possible poses over a position grid and visualize the distribution. |
| Sampling-based odometry | `sample_motion_model`, `plot_sample_motion_model`: sample noisy controls and propagate robot poses. |
| Multi-step evaluation | `evaluate_sample_odometry`: propagate 1,000 samples over an odometry sequence, compare their estimated mean with the noise-free trajectory, and visualize a confidence ellipse. |

This project implements the motion model (prediction) component; it is not a full particle filter with measurement updates or resampling.

## Repository layout

- [ex3.ipynb](ex3.ipynb): demonstrations and exercise explanations.
- [ex3.py](ex3.py): numerical motion-model functions and plots.
- [members.txt](members.txt): original exercise team information.
- [tests/](tests/): numerical regression tests.

## Getting started

~~~bash
git clone https://github.com/youssefghazali80/Probabilistic-Robots-motion-models.git
cd Probabilistic-Robots-motion-models
python -m venv .venv
# macOS/Linux:
source .venv/bin/activate
# Windows PowerShell (instead of source):
# .venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
jupyter lab ex3.ipynb
~~~

Select the environment's Python kernel and run cells in order. The notebook imports `ex3.py`; running the module directly does not generate the notebook's plots. Grid evaluation can take time, and sampling is stochastic.

~~~bash
python -m unittest discover -s tests -v
~~~

The tests cover inverse odometry, in-place rotation, sampling with zero noise, probability density, and nonzero initial headings during pose propagation. In-place rotations use zero initial rotation when there is no translation. Samples in both plotting and evaluation helpers start from the complete supplied pose, including heading.

## Limitations

This is a planar educational odometry model. Its density uses a variance floor for zero-noise inputs, and the sampled distribution can differ from its mean or confidence ellipse. Full localization would require a sensor model and an appropriate measurement update or resampling procedure.
