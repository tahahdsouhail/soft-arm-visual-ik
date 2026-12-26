# Visual inverse kinematics for a soft continuum arm

**Taha Souhail Haddaoui** · Soft robotics · MATLAB · Convolutional neural networks

I built a MATLAB model of a two-section continuum arm, generated motion data and trained a convolutional network to predict **six force commands**. Each feedback step combines the target image, the current view of the arm and an encoding of the forces already applied. I tested the resulting controller in **65 recorded trials** covering convergence, image shifts and rotations, occlusion and changes in stiffness.

A geometric ambiguity emerged from the reference library. **Two tips 90 mm apart produce exactly the same top-view image.** The saved network, reference poses and experiment logs let a reader trace this effect from the arm geometry to the controller input.

[Arm model](matlab/arm_static_forward_step2_tuned.m) · [Reference library](matlab/step3_reference_library/reference_shape_table.csv) · [CNN training](matlab/train_visual_ik_cnn_step6.m) · [Closed-loop experiment](matlab/run_closed_loop_experiment_step8.m)

## Shape control in the reference paper
<img width="1190" height="432" alt="Convolutional controller from the reference paper" src="https://github.com/user-attachments/assets/d6758b3b-4297-441b-848c-a8fabfdefc37" />

*Convolutional-neural-network-based kinematic shape controller. The deep network provides the control actions that iteratively take the robot to the target
shape given the current shape and control action (this image was taken from the original paper).*

<img width="807" height="220" alt="Comparison of target and final shapes in the reference paper" src="https://github.com/user-attachments/assets/03ed8f85-27fa-4f86-86e9-86d47dc9a75c" />

*Examples of target (in red) and final resulting states (in cyan) using the proposed shape controller. Intersecting regions are shown in black. The images
are taken directly from the convolutional network inputs of size 128 × 128 (this image was taken from the original paper).*
## What the camera sees

| ID 1 · Tip height 250 mm | ID 80 · Tip height 223 mm |
|:---:|:---:|
| ![Top mask and three-dimensional geometry for the uncompressed arm](figures/3_db1.jpg) | ![Top mask and three-dimensional geometry with the second section compressed](figures/3db80.jpg) |

*These MATLAB previews pair each projected image with its three-dimensional geometry. Both arms are straight, but compressing the upper section changes the height.*

The [renderer](matlab/render_shape_binary_image_step3.m#L15-L34) keeps the first two coordinates of each disk centre. It centres the projection and rescales it for each pose. Compare the uncompressed arm in row 1 of the [reference table](matlab/step3_reference_library/reference_shape_table.csv) with row 126, where all six forces reach 150 N. The height drops from 250 to 160 mm. Both images contain the same 32 foreground pixels.

| ID 1 | ID 126 | ID 117 | ID 161 | ID 181 |
|:---:|:---:|:---:|:---:|:---:|
| ![Mask for target 1](matlab/step3_reference_library/images/shape_0001_single_ch1.png) | ![Mask for target 126](matlab/step3_reference_library/images/shape_0126_uniform_both.png) | ![Mask for target 117](matlab/step3_reference_library/images/shape_0117_paired_35.png) | ![Mask for target 161](matlab/step3_reference_library/images/shape_0161_random_structured.png) | ![Mask for target 181](matlab/step3_reference_library/images/shape_0181_random_structured.png) |

The library contains **186 labels, 127 distinct force vectors and 97 distinct masks**. Matching image pixels alone cannot establish that the arm reached the intended three-dimensional shape.

## From forces to feedback

| Stage | Implementation | Saved evidence |
|---|---|---|
| Geometry | [Parameters](matlab/build_params_static_shape_control.m) and [forward model](matlab/arm_static_forward_step2_tuned.m) map two groups of three forces to disk positions through ten compliant gaps. | [MATLAB geometry preview](figures/2.png) |
| Reference targets | The [library generator](matlab/generate_reference_shape_library_step3.m) stores an image, force vector and tip position for each label. | [Complete reference library](matlab/step3_reference_library/reference_shape_library.mat) |
| Motor exploration | The [sampling procedure](matlab/generate_motor_babbling_dataset_step4.m) varies the inputs and records consecutive images. | [Sample timeline](matlab/step4_babbling_dataset/babbling_timeline_table.csv) and [two adjacent frames](figures/4_db20.jpg) |
| Supervised learning | The [pair builder](matlab/build_visual_ik_training_pairs_step5.m) stacks the desired image, encoded current forces and current arm image. The [network](matlab/train_visual_ik_cnn_step6.m#L56-L91) predicts the next six forces. | [Training pairs](matlab/step5_visual_ik_pairs/visual_ik_pairs.mat), [saved network](matlab/step6_visual_ik_net/visual_ik_net_step6.mat) and [per-channel RMSE](matlab/step6_visual_ik_net/rmse_per_channel.csv) |
| Closed loop | The [controller](matlab/run_closed_loop_experiment_step8.m#L86-L112) blends predicted and current commands, limits each force and renders the new shape. | [Target 25 rollout](figures/7_1.jpg) and [per-step log](matlab/step8_experiments/exp8a_convergence/conv_target_025.csv) |

## Recorded experiments

The controller receives the perturbed feedback image. The experiment scores the clean simulated output against the target using the mean absolute pixel difference on a 0–255 intensity scale. Each CSV also records tip coordinates in metres. Image error and tip distance answer different questions.

| Experiment | Archived cases | Summary | Example MATLAB log |
|---|---:|---|---|
| Target convergence | 4 | [Four target labels](matlab/step8_experiments/exp8a_convergence/exp8a_convergence_summary.csv) | [Target 25](matlab/step8_experiments/exp8a_convergence/conv_target_025.mat) |
| Translation and rotation | 40 | [Image transformations](matlab/step8_experiments/exp8b_translation_rotation/exp8b_translation_rotation_summary.csv) | [6 px shift](matlab/step8_experiments/exp8b_translation_rotation/trans_target_025_dx_6_dy_0.mat) · [20° rotation](matlab/step8_experiments/exp8b_translation_rotation/rot_target_025_rot_+20.mat) |
| Partial occlusion | 16 | [Occlusion rectangles](matlab/step8_experiments/exp8c_occlusion/exp8c_occlusion_summary.csv) | [Second rectangle](matlab/step8_experiments/exp8c_occlusion/occ_target_025_rect_02.mat) |
| Reduced stiffness | 5 | [Stiffness sweep](matlab/step8_experiments/exp8d_stiffness_reduction/exp8d_stiffness_reduction_summary.csv) | [80% stiffness](matlab/step8_experiments/exp8d_stiffness_reduction/stiff_target_025_scale_0.80.mat) |

**Interpreting convergence.** Target IDs 1, 25, 50 and 80 share an identical mask. All four convergence logs have the same values, including a final image error of 9.416199. These labels exercise one target image. They do not establish convergence across four distinct visual targets.

**Interpreting the CNN.** The archived [training script](matlab/train_visual_ik_cnn_step6.m#L91) uses the test partition for validation during training. The reported channel errors are diagnostics for that split. An independent evaluation would require separate trajectories reserved before fitting.

## Explore the original simulation

Open a working copy of [matlab](matlab/) as the current MATLAB folder. The scripts use relative paths and some write results under fixed names. Preserve the recorded outputs before regenerating data.

1. Run [demo_static_shape_robot_step2](matlab/demo_static_shape_robot_step2.m) without arguments to inspect the reduced geometry.
2. Load the supplied Step 3 MAT file. The header of [preview_reference_shape_library_step3](matlab/preview_reference_shape_library_step3.m) shows how to inspect a saved target. Compare IDs 1, 80 and 126.
3. With Deep Learning Toolbox, [evaluate_visual_ik_cnn_step6](matlab/evaluate_visual_ik_cnn_step6.m) loads the saved network and pair set. [run_closed_loop_target_step7](matlab/run_closed_loop_target_step7.m) uses target 25 in reference mode by default. Image display and perturbation functions use MATLAB image-processing routines, including `imshow` and `imrotate`.
4. The [Step 8 experiments](matlab/step8_experiments/) contain the per-run CSVs and selected full MATLAB logs. The numbered `exp8` functions in [matlab](matlab/) define each sweep.

The Step 4 tables contain 12,000 consecutive pairs. The saved Step 5 set contains 1,200. They are different snapshots. The large Step 4 MAT file and individual frame directory are omitted. To explore the babbling mode, generate that dataset first. The supplied reference library, Step 5 pairs and Step 6 network can be inspected directly.

## Project context

I built the reduced MATLAB simulation and explored image-based control as a course reproduction inspired by Almanzor et al., [Static Shape Control of Soft Continuum Robots Using Deep Visual Inverse Kinematic Models](https://doi.org/10.1109/TRO.2023.3275375), *IEEE Transactions on Robotics*, 2023. The projection issue and error values describe this local implementation. The project uses a quasi-static model with reconstructed geometry and empirical scaling.
