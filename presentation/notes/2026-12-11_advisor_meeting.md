# Speaker notes: 2026-12-11_advisor_meeting.pptx

Edit the text under each heading, then `deck.py notes-import`. Keep the headings.

## Slide 1: A Probabilistic Framework for Safe and Reliable Autonomous Vehicles as Digital-Twins

Today I want to walk through the story of the paper before we refine the result slides: from the motivation, through why we correct first, to the architecture, how we detect and how we explain a fault. The live results are in hand; what I want from you is whether this story holds together and where it is weak.

## Slide 2: Detecting a fault is not enough

Most fault-detection work, including our own earlier work, stops at a flag: a fault exists. A flag does not drive the car. Once something is wrong the vehicle has to do something.

Look at what an AV stack can do today, with Autoware, the open-source stack we run, as the example. Its diagnostics are self-checks: each module watches its own health. NDT checks its matching score, the EKF its covariance, everything checks for timeouts. And the response is a switch: carry on, or trigger the minimal-risk manoeuvre, which is a stop.

That leaves two failure modes. A sensor that is wrong but self-consistent passes its own check. A LiDAR mounting error makes NDT match the map perfectly, just in the wrong place; a gyro with a scale error is integrated happily by the EKF. So the stack carries on, steering on a faulty belief. And when a check does trip, a stop is the only answer it has, even for a harmless fault; at speed a stop can also come too late.

(If asked: in our experiments Autoware runs with its localization diagnostics relaxed so that we can watch the fault play out. In the strict configuration some of these faults trigger the stop, which is the middle column. That is a design property of the stack, not something we need to measure.)

What we want is the third column: correct the fault and keep driving, and stop only when stopping is the only safe alternative.

## Slide 3: Problem statement

Formally. A vehicle runs an AV stack. Its sensors observe the same motion in different ways. At an unknown time one sensor becomes faulty, with a shape we do not know in advance.

We need four things: detect it before the consequence and without false alarms; isolate which sensor without assuming the fault type; correct it so the car keeps driving; and decide whether correcting is enough.

The decision rule, read left to right: we correct, unless there is some explanation m in the plausible set for which the twin, run with that fault size and with the correction applied, leaves the road. Then we stop. m is a fault explanation: which sensor and its error model. Theta-hat-m is the size of the error fitted for that explanation. The plausible set is every explanation the data cannot rule out, so uncertainty is carried, not averaged away. The twin is a model of the stack's own loop and the car. Stays on the road means in its lane and inside the road edge for the next 60 seconds.

The constraint that makes it practical: no retraining and no changes inside the stack. Relays on its inputs and a stop request through its own gate.

## Slide 4: Faults cause harm; the AV stack alone lets it happen

First, the problem is real. These are the control trials: the same faults, injected the same way, with the AV stack alone, no supervisor. Each line is one trial, the car's offset from its planned path after the fault starts.

A red cross is harm: the car leaves its lane, more than 1.5 metres off its path, or crosses the road edge, whichever comes first. The offset alone does not tell you which: under the LiDAR faults the car is on the road edge at less than a metre, because the lane is next to the edge. So harm is about where the car is, not how far it moved.

The black squares show what came next. 17 of the 30 harmful trials ended stuck: the car stopped off its path and never reached its goal. That is every harmful gyro trial and three LiDAR ones. The other 13 drove on with the car 35 to 75 centimetres over the road edge, onto the kerb, and still counted as "goal reached". So goal reached hides harm.

The last panel is the contrast: a 2-degree LiDAR yaw error. Our detector fires on it just as it does on the 5-degree one, and it is harmless. So an alarm alone does not say act.

## Slide 5: Same consequence, different paths, different clocks

Each row is a fault type; each mark is one control trial, at the time it was harmed. Filled circles are route A, open triangles route B.

Different faults reach the same consequence in different ways. A LiDAR mounting error corrupts NDT itself, the EKF follows it, and the car is at the road edge in two to four seconds. A gyro scale or stuck fault does nothing on a straight road; it bends the belief only when the car turns.

And the same fault has different clocks. Gyro stuck: about 6 seconds on route A, about 26 seconds on route B. Scale: 9 seconds or 29. When harm comes is set by the road ahead, not by the fault.

So waiting for a prediction before acting is a bet you lose on the fast faults: to predict the consequence you first have to size the fault, and the LiDAR faults are at the road edge in two seconds. That is why the design corrects as soon as we know which sensor is wrong, and uses the prediction afterwards, to decide whether correcting is enough.

(If asked "what if stopping right away was the right call?": the stack's own emergency functions, emergency braking and the obstacle stop, stay on; we never override them. Our supervisor handles the case they do not: a faulty belief that drives the car off the road with nothing in the way. See backup.)

Because the deadline depends on the road, and later on what else is around the car, the prediction needs two models: one of the vehicle and one of the world.

## Slide 6: From one learned twin to two: the vehicle and the world

In the T-ITS paper and the proposal, the digital twin was one learned model, the ST-GAT, trained on nominal driving. It predicts the ego vehicle and the scene together, and a fault shows as a residual between its forecast and what happens.

That had three limits for this problem. The residual lags: the fault has to move the vehicle away from a forecast before it shows. It cannot say which sensor is wrong. And it cannot tell us what a correction would do, because it has no notion of the stack's loop.

So we split the twin. The vehicle twin is physics, built from Autoware's own source: localization, the controller, the car. We use it to isolate, to correct and to predict the consequence of each action. That is this paper. The world twin is where the ST-GAT goes: other road users' futures under each ego action, which answers whether a stop or a correction is safe for the cars around us. That is part two.

## Slide 7: Architecture

Top: the AV stack, unchanged. Sensors feed localization: NDT matches the LiDAR point cloud q to the map and gives a pose; the EKF fuses that with the gyro rate and wheel speed into the belief x-hat. The planner plans on the belief, the MPC steers to follow the plan, the control gate passes the commands to the car, and the car's true motion is what the sensors see next. The only things we add to the stack are relays on the sensor inputs, and we use the gate's existing external stop.

Bottom: the supervisor. It taps the gyro rate, the steering angle and speed, and the NDT pose. Analytical redundancy turns them into three residuals, C, K and Y. Detection compares their one-second changes with a conformal band from fault-free driving and raises an alarm. The explanation fits each sensor's error models, names the sensor and keeps the plausible set with the fitted sizes.

That fitted error is used twice. Correct: it goes up to the relays and is undone on the faulty input: for the gyro, the EKF gets the car model's yaw rate instead; for the LiDAR, every point is rotated and shifted back. That happens about 0.3 seconds after the sensor is named. Predict: the vehicle twin, a model of this same loop, runs each action under each plausible explanation. Respond keeps the correction, or sends a stop request to the gate if correcting is not safe. In part two the world twin adds the other road users to the prediction.

## Slide 8: Analytical redundancy: three estimates of one motion

I used to call this module redundant sources, but that undersells it: the car does not carry three copies of a sensor. The sensors measure different things. The LiDAR matched to the map gives a pose. The gyro gives a yaw rate. The steering angle and wheel speed give a curvature and a speed. What makes them redundant is a model of the car. In fault diagnosis this is called analytical redundancy: redundancy from a model instead of duplicate hardware.

The model is the kinematic bicycle, with a slip term identified from fault-free driving because the simulated car understeers. With it, each sensor gives the change of heading: NDT directly, the gyro by integrating its rate, the steering and speed by integrating the model's yaw rate.

C compares NDT with the gyro, K the steering model with the gyro. Y is NDT's own sideways motion: the sideways part of each NDT step, in NDT's own heading. A car cannot slide sideways, so a correct NDT keeps Y flat. The alarm reads the one-second change of each, C1, K1, Y1.

The design choice is which quantities to compare. We cannot list every way a sensor fails, but we can list the sensors, so the residuals are chosen so that each sensor leaves its own pattern, the table: gyro moves C and K, NDT moves C and Y, steering only K.

## Slide 9: No prediction lag: residuals exist when the data arrive

This answers one of the main limitations raised at my comprehensive exam: a detector built on a predictive model is late by construction.

With a forecast residual, the fault has to physically move the vehicle away from what the model forecast, and that difference has to exceed the forecast's own error band, which is wide, because forecasting traffic is hard. Detection waits for the consequence to start.

An analytical residual compares two measurements of the same instant. No forecast, no horizon. The noise floor is the sensors' own. A 5-degree LiDAR yaw error appears in C at the next NDT update.

On the same recorded faults the analytical alarm comes 0.01 to 0.04 seconds after a LiDAR mount fault and about 0.1 to 0.2 seconds after a gyro bias. Gyro scale and stuck faults take longer, a second to several, but that is physics, not lag: a scale error is invisible while the car drives straight, and shows the moment it turns.

The comparison at the bottom replays the same 56 recorded fault trials through the ego ST-GAT, alarming on its forecast residuals with a conformal score and CUSUM at 6 nominal alarms per hour, which is a looser operating point than ours, so it favours the ST-GAT. Medians: LiDAR yaw 5 degrees, 0.03 s against 5.6 s; gyro bias, 0.12 s against 16 s; gyro stuck, 6.7 s against 26 s. On the small 0.03 bias the forecast detector takes about a minute and misses two of six. Gyro scale is a tie at about 12 s, because both have to wait for a turn, so I don't use it as evidence. One fair note: a 1 m LiDAR step does show in the forecast residual within half a second; the lag is for drifts, which is most faults.

## Slide 10: Detect: a conformal band from fault-free driving

Detection asks one question: is this residual still behaving the way it does in fault-free driving? We answer it with split conformal prediction, which needs no assumption about the residual's distribution.

We take 3.5 hours of fault-free driving: all 78 nominal drives on 26 routes, 7 more drives with the LiDAR relay in the loop, and the part of every development trial before the fault starts. We cut it into one-second blocks, 12,571 of them, and for each block and residual record the peak of its one-second change. The threshold q is a rank in that list: the ceil((n+1)(1 − alpha/3))-th smallest. If fault-free seconds are exchangeable, a new fault-free second exceeds q with probability at most alpha over 3 for each residual, so at most alpha for the three together.

The level is the strictest these data support: alpha/3 = 1/(n+1), which makes q the largest value seen in calibration. That bounds false alarms at 0.024 percent of fault-free seconds, under 0.9 per hour. A looser level, 0.1 percent per second, gave a slightly tighter band but alarmed on four real, tiny NDT jumps in fault-free stretches, so we kept the strict one.

Checked on data that never touched q: the six live fault-free drives from this week plus the pre-fault part of the held-out trials, 2,115 seconds: no second crosses the band, in any channel.

Caveat to state: consecutive seconds are not independent, so exchangeability is approximate; the held-out check is what we lean on.

This step only detects. It says something is wrong, not what.

## Slide 11: The band on a drive it has never seen

Left: the calibration scores for each residual, the per-second peak, on a log count axis, with the band q in red, the largest value seen in 3.5 hours. Right: a live fault-free drive from this week, never used to set q, with the band in grey. It stays inside, with a clear margin, in all three channels.

K has the widest band: the steering-based yaw rate is the least accurate witness, mostly from tyre slip in turns, which is why it is slip-corrected. C has the tightest: NDT and the gyro agree to a few hundredths of a degree per second.

## Slide 12: Under a fault: a 5° LiDAR mounting error

Now a fault, a control trial with a 5-degree LiDAR yaw error. Top: the three heading estimates, psi-NDT in black, G from the gyro dashed orange, W-k from steering and the car model dotted aqua. Before onset they lie on top of each other. At onset NDT jumps by 5 degrees while the gyro and steering keep agreeing.

Below, the residuals with their conformal bands. C1 steps by 5 degrees at once: the alarm comes 0.02 seconds after onset. K1 stays inside its band: neither of its sensors moved. Y1 jumps and ramps: the car's real forward motion, seen in a heading rotated by 5 degrees, looks sideways. C and Y with K quiet is NDT's signature, so the sensor is named without knowing the fault type.

The red line is when this car, with the AV stack alone, reached the road edge: 3.4 seconds. The alarm leaves over three seconds.

## Slide 13: Under a fault: gyro scale ×1.8

The gyro is a different picture. The gyro reads 1.8 times the true yaw rate. On a straight road that is 1.8 times zero, so nothing happens. When the car starts turning, about three seconds in, G, the integrated gyro, runs away from NDT and from the steering estimate, which keep agreeing.

So C1 and K1 leave their bands together, and Y1 stays flat because NDT is fine. C and K with Y quiet is the gyro's signature. The alarm comes 3.7 seconds after onset, but less than a second after the fault first had any effect. The curves stop at 7.5 seconds because the heading error has grown so large that NDT stops matching altogether.

The red line: harm with the AV stack alone, at 9.9 seconds. The fault that takes longer to detect is also the one that takes longer to hurt. That is the next slide.

## Slide 14: Slow to detect means slow to harm

Every harmful control trial, on a log time axis. The blue dot is when our detector alarms on that recording, the red cross when the car, with the AV stack alone, was harmed. The grey bar between them is the time left to act.

The faults we detect late are exactly the ones that take long to cause harm: a gyro scale or stuck fault is invisible until the car turns, and it cannot hurt the car until then either. The LiDAR faults are detected within hundredths of a second and harm in two to four seconds. So detection is never the bottleneck: in every harmful trial the alarm comes before the harm. What is tight is the time left after detection on the fast faults, which is why the response must not wait for the prediction.

Honest caveat: on route B the gyro faults leave only a few seconds, because the turn that reveals the fault is the same turn that takes the car off the road.

## Slide 15: Explain: which sensor, how much, and how sure

Once a residual has left its band we know something is wrong. Now we explain it.

Each sensor has a standard error model from the fault-diagnosis textbooks: the gyro a bias, a drift and a gain error; NDT a heading and a lateral offset, each possibly drifting; the steering an offset and a gain. And if none of these shapes fits, a free curve per sensor, so a fault we never modelled still gets a sensor, just not a name.

We fit every one of them to the three residuals at once and compare how well each explains the data. We do not pick one answer. Every explanation the data cannot rule out stays in the plausible set, with its fitted size. That is how uncertainty is carried: as a set of explanations, not one number.

And the set is used twice. Correct: undo the fitted error on that sensor's input. Predict: run the vehicle twin under each explanation in the set, and stop only if one of them leaves the road even when corrected.

## Slide 16: The test re-runs every 0.1 s until the answer settles

How the choice is made, and how it evolves. From the alarm on, every tenth of a second, as a new NDT pose arrives, we refit every error model on the window from 3 seconds before the alarm to now, and score each with BIC, the Bayesian information criterion. The box explains it: fit error in units of the fault-free noise, plus a penalty per parameter. Lower is better.

The plot shows, for the best model of each sensor, how much worse it is than the overall best; each dot is one re-run. The sensor is named when every other sensor is worse by at least 10, which Kass and Raftery call very strong evidence, fixed before any trial was scored. For the LiDAR fault the gyro and no-fault explanations are thousands worse from the first step: NDT is named at the alarm. For the gyro scale fault NDT is only 15 worse at first and pulls away as the turn continues.

Settled means the predicted effect of the best explanation stops changing, within 10 percent over half a second, or at most 6 seconds after the alarm. Then the plausible set and its sizes go to the twin.

## Slide 17: Selected model vs measured residuals

What the selected model looks like against the data. Grey dots are the measured residuals, blue the selected model: solid over the window the test used at the decision, dashed beyond it, where it is a prediction.

Left, the LiDAR yaw fault: the selected model is an NDT heading-and-lateral offset, one step. It reproduces the 5-degree step in C, the flat K, and the ramp in Y, and keeps predicting Y correctly seconds after the decision.

Right, the gyro scale fault: the selected model is a gyro gain error. It reproduces C and K growing together through the turn, and the prediction after the decision holds closely. The small Y drift it does not explain, a few centimetres, is the simulated car's rear-axle slip in the turn, not the fault.

This is the model that is then undone on the sensor input, and put into the twin.

## Slide 18: Faults outside the library: the sensor is still found

The claim "we list sensors, not faults" has to be tested on faults we did not model. We injected 13 fault shapes that are not in any error model, oscillating errors, intermittent faults, latency, an along-track NDT step, steering faults, into 19 recorded fault-free drives, at onsets every 20 seconds: 1274 injections, open loop.

Of those detected, the right sensor is named 94 percent of the time, 1049 of 1113. The old fixed library of six fault shapes managed 84 percent. Steering faults, which the old library could not even detect, are now found. What is not caught: an NDT step along the direction of travel, which none of our residuals can see, and sensor latency, which looks like noise until it is large. Oscillating faults get the right sensor but their future is unpredictable.

Status: this is offline, with the conformal thresholds. On the 13 drives we scored earlier with the old thresholds the number is the same, 94.5 percent. A live test of unmodelled faults is in the backlog. We have enough live data to say how offline results transfer: offline and live decisions agreed on 54 of 57 live trials.

## Slide 19: Backup: what if stopping at once is the right call?

The objection to correcting first: if a stop was needed immediately, waiting for the prediction costs time. Two answers.

First, we do not replace the stack's own safety functions. Emergency braking and the obstacle stop stay on and keep their own triggers; our supervisor never overrides them. A situation where an immediate stop is right because something is in the way is handled by them, exactly as without us.

Second, for the case we add, a faulty belief steering the car off the road with nothing in the way, the correction is itself the fastest protective action: it removes the cause 0.3 seconds after the sensor is named. An early check runs the twin with the correction at that same moment, and stops at once if even the corrected car leaves the road. The full prediction then refines this.
