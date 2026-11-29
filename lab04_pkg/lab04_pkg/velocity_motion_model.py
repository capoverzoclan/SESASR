
import numpy as np
import matplotlib.pyplot as plt
from math import cos, sin, degrees
import matplotlib as mpl
from matplotlib.lines import Line2D
from pathlib import Path

arrow = u'$\u2191$'

def evaluate_sampling_dist(mu, sigma, n_samples, sample_function, n_bins=100):
    """ 
    Evaluate the sampling distribution by generating samples, 
    computing mean and std dev, and plotting a histogram. 
    """
    samples = []

    for i in range(n_samples):
        samples.append(sample_function(mu, sigma))

    print("%30s : mean = %.3f, std_dev = %.3f" % ("Normal", np.mean(samples), np.std(samples)))

    count, bins, ignored = plt.hist(samples, n_bins)
    # plt.plot(bins, norm(mu, sigma).pdf(bins), linewidth=2, color='r')
    plt.xlim([mu - 5*sigma, mu + 5*sigma])
    plt.title("Normal distribution of samples")
    plt.grid()
    # plt.savefig("velocity_model_gaussian_dist.pdf")
    plt.show()

def sample_velocity_motion_model(x, u, a, dt):
    """ 
    Sample velocity motion model.
    Arguments:
    x -- pose of the robot before moving [x, y, theta]
    u -- velocity reading obtained from the robot [v, w]
    a -- noise parameters of the motion model [a1, a2, a3, a4, a5, a6]
    dt -- time interval of prediction
    """
    v_hat = u[0] + np.random.normal(0, a[0]*u[0]**2 + a[1]*u[1]**2)
    w_hat = u[1] + np.random.normal(0, a[2]*u[0]**2 + a[3]*u[1]**2)
    gamma_hat = np.random.normal(0, a[4]*u[0]**2 + a[5]*u[1]**2)

    if abs(w_hat) < 1e-6:
        w_hat = 1e-6 if w_hat >= 0.0 else -1e-6

    r = v_hat/w_hat
    x_prime = x[0] - r*sin(x[2]) + r*sin(x[2]+w_hat*dt)
    y_prime = x[1] + r*cos(x[2]) - r*cos(x[2]+w_hat*dt)
    theta_prime = x[2] + w_hat*dt + gamma_hat*dt
    theta_prime = (theta_prime + np.pi) % (2 * np.pi) - np.pi

    return np.array([x_prime, y_prime, theta_prime])


def main():
    plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    "mathtext.fontset": "stix",
    "axes.labelsize": 8,
    "xtick.labelsize": 7,
    "ytick.labelsize": 7,
    "legend.fontsize": 7
    })

    plt.close('all')

    ###### Exercise 1 ########
    n_samples = 500
    dt = 0.5

    x = [2, 4, 0] # initial pose
    u = [1.8, 1] # velocity command (linear and angular)
    a1 = [0.1, 0.1, 0.00001, 0.00001, 0.00001, 0.00001] # noise variance 1
    a11 = [0.00001,  0.00001, 0.1, 0.1,  0.00001,  0.00001]
    a2 = [0.01, 0.01, 0.1, 0.1, 0.1, 0.1] # noise variance 2

    x_prime1 = np.zeros([n_samples, 3])
    x_prime11 = np.zeros([n_samples, 3])
    x_prime2 = np.zeros([n_samples, 3])
    np.random.seed(42)
    for i in range(n_samples):
        x_prime1[i,:] = sample_velocity_motion_model(x, u, a1, dt)
        x_prime11[i,:] = sample_velocity_motion_model(x, u, a11, dt)
        x_prime2[i,:] = sample_velocity_motion_model(x, u, a2, dt)

    # Nominal trajectory without uncertainty
    t = np.linspace(0, dt, 100)
    R = u[0] / u[1]

    x_nom = x[0] - R*np.sin(x[2]) + R*np.sin(x[2]+u[1]*t)
    y_nom = x[1] + R*np.cos(x[2]) - R*np.cos(x[2]+u[1]*t)

    sample_groups = [
        (x_prime1, "Linear uncertainty", "#F4A261", "#A85D00", "o"),
        (x_prime11, "Angular uncertainty", "#0072B2", "#003F5C", "^"),
        (x_prime2, "Combined uncertainty", "#A8DDB5", "#4F8F73", "s"),
    ]
    all_positions = np.vstack(
        [x_prime1[:, :2], x_prime11[:, :2], x_prime2[:, :2],
         np.column_stack((x_nom, y_nom)), np.asarray(x[:2])[None, :]]
    )
    x_padding, y_padding = 0.1, 0.08
    x_limits = (all_positions[:, 0].min() - x_padding,
                all_positions[:, 0].max() + x_padding)
    y_limits = (all_positions[:, 1].min() - y_padding,
                all_positions[:, 1].max() + y_padding)

    fig, axes = plt.subplots(3, 1, figsize=(6.4, 9.5), sharex=True, sharey=True)
    heading_length = 0.07

    for ax, (samples, title, color, heading_color, marker) in zip(axes, sample_groups):
        ax.scatter(samples[:, 0], samples[:, 1], s=13, color=color,
                   alpha=0.58, linewidths=0, marker=marker, zorder=2)

        headings = samples[::50]
        ax.quiver(headings[:, 0], headings[:, 1],
                  heading_length * np.cos(headings[:, 2]),
                  heading_length * np.sin(headings[:, 2]),
                  angles='xy', scale_units='xy', scale=1, pivot='tail',
                  color=heading_color, width=0.003, headwidth=4,
                  headlength=5, zorder=4)

        initial_marker = mpl.markers.MarkerStyle(marker=arrow)
        initial_marker._transform = initial_marker.get_transform().rotate_deg(
            degrees(x[2]) - 90
        )
        ax.scatter(x[0], x[1], marker=initial_marker, s=90, color='black',
                   zorder=5)
        ax.plot(x_nom, y_nom, 'k--', linewidth=1.2, zorder=1)
        ax.scatter(x_nom[-1], y_nom[-1], marker='*', color='black',
                   s=55, zorder=5)

        ax.set_title(title, fontsize=10)
        ax.set_ylabel("y [m]")
        ax.set_xlim(x_limits)
        ax.set_ylim(y_limits)
        ax.set_aspect('equal', adjustable='box')
        ax.grid(alpha=0.22)
        ax.tick_params(labelsize=8)

    axes[-1].set_xlabel("x [m]")
    fig.suptitle("Velocity Motion Model Sampling", fontsize=13, y=0.98)
    fig.text(0.5, 0.94, "500 samples per condition; arrows show sampled final headings",
             ha='center', fontsize=8)

    reference_handles = [
        Line2D([], [], color='black', marker='>', linestyle='None',
               markersize=8, label='Initial pose'),
        Line2D([], [], color='black', linestyle='--',
               label='Nominal trajectory'),
        Line2D([], [], color='black', marker='*', linestyle='None',
               markersize=8, label='Nominal final pose'),
    ]
    fig.legend(handles=reference_handles, loc='lower center', ncol=3,
               bbox_to_anchor=(0.5, 0.02), frameon=False, fontsize=8)
    fig.subplots_adjust(left=0.14, right=0.98, top=0.9, bottom=0.1, hspace=0.18)

    output_dir = Path(__file__).resolve().parents[2] / "lab04_data" / "img"

    output_dir.mkdir(parents=True, exist_ok=True)

    fig.savefig(output_dir / "task0_motion_sampling.pdf")
    fig.savefig(output_dir / "task0_motion_sampling.png", dpi=300)

    plt.show()



if __name__ == "__main__":
    main()
