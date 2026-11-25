"""Time-discounted contact evidence on already planned, sparsely sampled paths.

This returns an equivalent discount cost, NOT an estimated physical stopping
or execution time. Full trajectory duration and feasibility remain unchanged.
"""
import numpy as np


def contact_time_costs(information, regional, contacts, progress, paths, config):
    """Discount each new increment once, at its predicted acquisition time.

    Geometry and regional information retain endpoint timing. Only candidate
    contact evidence receives earlier credit. Unqueried paths retain endpoint
    cost. Normalization matches combine_focused's 20/40/40 mixture including
    its zero-region fallback. No actual future measurements are inputs.
    """
    if config.rule != 'discounted_gain' or config.metric != 'trajectory_time' or config.weight <= 0:
        raise ValueError('Timed contacts require positive discounted trajectory-time cost')
    information=np.asarray(information,float);regional=np.asarray(regional,float)
    contacts=np.asarray(contacts,float)
    if contacts.sum() <= 1e-9:return {}
    mix=.5*regional/max(regional.sum(),1e-12)+.5*contacts/contacts.sum()
    coefficient=.8*.5/contacts.sum()/max(mix.sum(),1e-12)
    result={}
    for index,samples in progress.items():
        duration=float(paths[index]['duration_s'])
        last_time=last_gain=discounted=0.
        for sample in samples:
            t=float(sample['t']);gain=float(sample['contact_gain'])
            if t<last_time or t>duration+1e-8 or gain<last_gain-1e-10:
                raise ValueError('Contact increments must be cumulative on a timed path')
            discounted+=max(0.,gain-last_gain)/(1+config.weight*t/config.reference_cost)**config.exponent
            last_time,last_gain=t,gain
        if not np.isclose(last_gain,contacts[index],atol=1e-9,rtol=1e-7):
            raise ValueError('Timed samples must include the full contact union at the endpoint')
        noncontact=max(0.,information[index]-coefficient*contacts[index])
        utility=noncontact/(1+config.weight*duration/config.reference_cost)**config.exponent+coefficient*discounted
        if information[index]<=1e-12 or utility<=1e-12:
            equivalent=duration
        else:
            equivalent=((information[index]/utility)**(1/config.exponent)-1)*config.reference_cost/config.weight
            equivalent=float(np.clip(equivalent,0.,duration))
        result[index]=dict(equivalent_cost_s=equivalent,planned_duration_s=duration,
            discounted_contact_gain=float(discounted),contact_gain=float(contacts[index]),
            discounted_information=float(utility),information_gain=float(information[index]),
            samples=samples,not_a_stopping_time_prediction=True)
    return result
