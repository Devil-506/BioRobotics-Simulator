import streamlit as st
from portfolio_ui import intro,evidence_panel
from validation import evaluate as extended_evaluate
import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from main import fk,ik,simulate
st.set_page_config(page_title="BioRobotics Simulator",page_icon="🤖",layout="wide")
st.title("BioRobotics Simulator")
st.caption("CONTROL SYSTEMS / PLANAR KINEMATICS")
st.warning("Educational simulation; no physical robot or patient connected.")
intro("Robotics and control workbench","Set a joint target → compare controllers → inspect robot geometry")
target=st.sidebar.slider("Joint target (rad)",-1.5,1.5,1.0,.1)
seconds=st.sidebar.slider("Simulation horizon (s)",2,15,5)
x=st.sidebar.slider("End-effector x", -1.7,1.7,1.0,.05)
y=st.sidebar.slider("End-effector y", -1.7,1.7,.5,.05)
if st.button("Compare controllers",type="primary"):
    st.session_state["response"]=(target,{c:simulate(c,target=target,seconds=seconds) for c in ["pid","fuzzy"]})
if "response" in st.session_state:
    st.header("Results")
    setpoint,results=st.session_state["response"]
    rows=[]
    for name,r in results.items():
        rows.append({"controller":name,"final_abs_error_rad":abs(setpoint-r[-1,1]),"RMSE_rad":np.sqrt(np.mean((setpoint-r[:,1])**2)),"peak_abs_torque":np.max(np.abs(r[:,3]))})
    st.dataframe(pd.DataFrame(rows),hide_index=True)
    st.caption("Lower RMSE means closer tracking. Lower torque is not necessarily better if tracking degrades.")
    t=results["pid"][:,0]
    frame=pd.DataFrame({"time_s":t,"target":setpoint,"PID":results["pid"][:,1],"Fuzzy":results["fuzzy"][:,1],"PID torque":results["pid"][:,3],"Fuzzy torque":results["fuzzy"][:,3]})
    st.subheader("Tracking response")
    st.line_chart(frame.set_index("time_s")[["target","PID","Fuzzy"]])
    st.subheader("Controller effort")
    st.line_chart(frame.set_index("time_s")[["PID torque","Fuzzy torque"]])
    st.download_button("Export trajectories CSV",frame.to_csv(index=False),"trajectories.csv","text/csv")
st.subheader("Two-link robot workspace")
fig,ax=plt.subplots(figsize=(5,5))
ax.set(xlim=(-1.8,1.8),ylim=(-1.8,1.8),aspect="equal",xlabel="x (model units)",ylabel="y (model units)")
ax.grid(alpha=.2)
from matplotlib.patches import Circle
ax.add_patch(Circle((0,0),1.7,fill=False,linestyle="--",edgecolor="#64748b",label="Outer reach"))
ax.add_patch(Circle((0,0),.3,fill=False,linestyle=":",edgecolor="#64748b",label="Inner reach"))
ax.legend(loc="upper right",fontsize=8)
st.caption("Reachable workspace: annulus between 0.3 and 1.7 model units.")
try:
    q1,q2=ik(x,y)
    joint=fk((q1,0),(1.,0.))
    end=fk((q1,q2))
    ax.plot([0,joint[0],end[0]],[0,joint[1],end[1]],"o-",linewidth=4)
    st.write(f"Joint angles: {np.degrees(q1):.1f}°, {np.degrees(q2):.1f}°")
except ValueError:
    st.info("Target outside reachable workspace.")
ax.scatter([x],[y],marker="x",s=100)
st.pyplot(fig)
plt.close(fig)

evidence_panel(extended_evaluate)
