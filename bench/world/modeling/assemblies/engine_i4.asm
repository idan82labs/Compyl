# Cutaway inline four, SOHC 2 valves/cyl, bore 80 stroke 86 rod 140, firing 1-3-4-2
assembly engine_i4
frames 1 97 fps 24
param bore=80 stroke=86 crank_radius=43 rod_length=140 cylinder_spacing=92 deck_height=213.54 valve_lift_max=7.5 firing_order=1,3,4,2
part block = block_i bore=80 pitch=92 deck=213.54 at 0,0,120
ground block
part head = head_i bore=80 pitch=92
part pan = oil_pan_i pitch=92 height=80
part crankshaft = crankshaft_i r=43 pitch=92
part camshaft = camshaft_i pitch=92
part flywheel = flywheel r=118
part crank_sprocket = sprocket teeth=20 bore=30
part cam_sprocket = sprocket teeth=40 bore=21.4
mate block.deck to head.deck fixed
mate block.pan to pan.rail fixed
mate block.crank to crankshaft.main revolute
mate head.cam to camshaft.axis revolute
mate crankshaft.rear to flywheel.bore fixed
mate crankshaft.front to crank_sprocket.bore fixed
mate camshaft.front to cam_sprocket.bore fixed
couple camshaft to crankshaft chain 1:2
chain timing on crank_sprocket, cam_sprocket
drive crankshaft at 7.5 deg/frame
fasten head to block with 5 x M10x190 bolt on bolt_*
pattern k = 1..4
part rod_{k} = con_rod l=140
part piston_{k} = piston bore=80 height=29.5
mate crankshaft.pin_{k} to rod_{k}.big revolute
mate rod_{k}.small to piston_{k}.pin revolute
mate block.bore_{k} to piston_{k}.axis prismatic
end
pattern k = 1..4
part valve_in_{k} = valve head=34
part bucket_in_{k} = bucket
part retainer_in_{k} = retainer
part spring_in_{k} = spring wire=3.5 d=22 free=48
mate head.valve_in_{k} to valve_in_{k}.axis prismatic
mate valve_in_{k}.tip to bucket_in_{k}.seat fixed
mate valve_in_{k}.keeper to retainer_in_{k}.seat fixed
spring spring_in_{k} from head.spring_in_{k} to retainer_in_{k}.seat
cam valve_in_{k} on camshaft.lobe_in_{k} face bucket_in_{k}.face
end
pattern k = 1..4
part valve_ex_{k} = valve head=30
part bucket_ex_{k} = bucket
part retainer_ex_{k} = retainer
part spring_ex_{k} = spring wire=3.5 d=22 free=48
mate head.valve_ex_{k} to valve_ex_{k}.axis prismatic
mate valve_ex_{k}.tip to bucket_ex_{k}.seat fixed
mate valve_ex_{k}.keeper to retainer_ex_{k}.seat fixed
spring spring_ex_{k} from head.spring_ex_{k} to retainer_ex_{k}.seat
cam valve_ex_{k} on camshaft.lobe_ex_{k} face bucket_ex_{k}.face
end
pattern k = 1..5
part cap_{k} = main_cap
part saddle_{k} = cam_saddle
mate block.cap_{k} to cap_{k}.seat fixed
mate head.saddle_{k} to saddle_{k}.seat fixed
fasten cap_{k} to block with 1 x M10x60 bolt on bolt
end
expect piston_1 travel 86mm
expect camshaft : crankshaft = 1 : 2
expect dof 1
expect clear
