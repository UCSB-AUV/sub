# Contributing

Members will be assigned issues that represent either actual issues with existing work or new functionality that needs to be implemented. These issues are organized into their respective areas under the `Projects` tab of this GitHub organization.

As you work through these issues, please respond to your assigned issue wtih any comments needed for clarification or other purposes. This will help us maintain a clear history of revisions and additions for future reference.

## How to write and push?
Create a branch / work on the branch for your assigned Project, name it `<Your Name>` (e.g. `Alvin`).
Always make sure to pull before you start working!!!
For the issues assigned to you in your
project, develop them inside the Project branch. Once your issue is finished, open a pull request to 
merge the Project branch with main, and link the pull request to the issue.

All functionality and issues must first be opened and assigned through an issue, then merged via a pull request to maintain a detailed history of development.
If you have a million "fixing stuff" commits on your branch (e.g. fixing a typo), squash them into a single commit first before opening a pull request.

As you push code for your issue, make sure you are commiting in small increments of functionality. This makes it easier for you to hunt down any errors, and for others to review your pull requests.

Your commit titles should be concise and precise. Any additional information can be added to the description field.

## Where to write and push?
New functionality / implementations should be pushed to the `src/` directory's subdirectories. This includes YAML files and similar for the configuration the AUV runtime (e.g. ros_gz_bridge configuration YAMLs).

Testing / simulation code should go into the `tests/` directory's subdirectories. Simulation tests should go into the `simulations/` subdirectory, and unit tests / tests targeting the code itself should go into subdirectories named after the parts of the AUV software those tests are targeting. 

Assets such as `urdf` and `sdf` files that represent actual objects or entities needed for simulations or runtime should go into the `assets/` folder, under the appropriate subdirectory.

Configuration for CICD, simulations / testing, and other "meta" operations concerning the AUV usually go in the root directory or the `config/` directory.


## Style

### Naming Conventions

#### General Conventions
Variable names should be concise and descriptive. For example, `frame_index` is a better iterator name than `i` inside a loop iterating over a video.

When unpacking multiple variables from a container in Python, unused ones should be named `_` (e.g. `for _, value in dict.items()`).

This project uses `snake_case` for variable and function names, such as `left_grabber_rotation_rad` and `calculate_area_meters`. This applies to both C++ and Python.

Variable and function names must contain the units of measurement that the quantity represented or returned uses if there is one.

#### Classes and Scopes
For class names, use `PascalCase`, such as `ObjectDetectionModel`.

Member variables should be prefixed with a `m_`, such as `m_count`.

Global variables should be prefixed with a `g_`, such as `g_forwarding_table`.

#### Mathematical
For matrices of common operations or intermediate solver steps (such as SVD or least squares), use single capital letters, and a `_t` for transpose or `_inv` for inverse (e.g. `U`, `S`, `V_t`, `A_inv`).

Otherwise, use `snake_case` to describe matrices and vectors, with a `_t` to denote a transpose or `_inv` to denote an inverse (e.g. `camera_world_pose_matrix_inv`, `camera_world_rotation_euler_t`).

Transpose and inverse goes after the unit specification. The order of inverse and transpose should follow the order in which the operations were applied to the original matrix.

### Comments
A good comment explains the purpose / intent behind a line / block of code that isn't immediately clear by reading the syntax.

For example, the following code snippet presents an algorithm for image compression using singular value decomposition. These are bad comments:
```python
# Read image and run SVD on it
image = plt.imread( "Paris.jpg" )
image_matrix = np.float64( image[:,:] )
U, S, V_t = npla.svd(image_matrix)

# get the squared frobenius norm of the singular values (total image information)
total_image_info = squaredFrobeniusNorm(S)

# multiply target_retainment_percent by total_image_info to get the wanted amount of image information
target_retainment_percent = 99.0
retainment_ratio = target_retainment_percent / 100.0
image_info_threshold = retainment_ratio * total_image_info

# loop to find the right value of num_sigmas
num_sigmas = 1

for singular_value_index, _ in enumerate(S):
    if squaredFrobeniusNorm(S[:singular_value_index]) >= image_info_threshold:
        num_sigmas = singular_value_index
        break
```
These comments add no value to the code. It is already clear what the code is doing on a syntax level, and the comments just explain this.
After reading this, I have no idea what the code actually accomplishes.

Instead, comments should describe the high-level function or important details needed to understand the code:
```python
# The following section calculates the number of singular values needed to retain target_retainment_percent of the image information.
image = plt.imread( "Paris.jpg" )
image_matrix = np.float64( image[:,:] )
U, S, V_t = npla.svd(image_matrix)

# The squared Frobenius norm of image_matrix's singular values is equivalent to the squared Frobenius norm of the image_matrix entries, which are both equal to the total image information.
total_image_info = squaredFrobeniusNorm(S)

# Calculating target_retainment_percent of the total image information, which is how much we want to retain from a subset of all singular values.
target_retainment_percent = 99.0
retainment_ratio = target_retainment_percent / 100.0
image_info_threshold = retainment_ratio * total_image_info

# Sweeping over singular value sets to determine the minimum number of singular values needed to retain target_retainment_percent of image information.
num_sigmas = 1

for singular_value_index, _ in enumerate(S):
    if squaredFrobeniusNorm(S[:singular_value_index]) >= image_info_threshold:
        num_sigmas = singular_value_index
        break
```
These are good comments, because they clarify what the code accomplishes at a high level.

### Docstrings

Functions / classes must be tagged with docstrings for readability and docs generation. All files must contain file header block describing:
- The file name (e.g. `publisher_member_function.h`)
- A brief description of the file (e.g. `Definition for a publisher node wrapper class.`)
- Author and GitHub username (e.g. `Alvin Lee (nitron532)`)
- Date of most recent change in YYYY-MM-DD format (e.g. `2026-11-29`)

Generally, header files `.h`, `.hpp`, or Python files defining a class contain docstrings.

C++ files use [Doxygen](https://www.doxygen.nl/manual/docblocks.html) and its docstring convention.

See [this GitHub example repo](https://github.com/jotavare/doxygen-example) for C/C++ header and implementation file Doxygen docstring examples.

Python files use [Sphinx](https://www.sphinx-doc.org/en/master/usage/restructuredtext/basics.html) and its docstring convention.

See [UCSB ArchLab's pyrtlnet repo](https://github.com/UCSBarchlab/pyrtlnet) for Sphinx docstring examples.

Implementation files don't normally contain docstrings for source code, but do contain comments explaining intent behind code (see above section)
