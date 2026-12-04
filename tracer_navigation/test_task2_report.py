import unittest
from copy import deepcopy
from task2_report import stop_evidence_errors
from task2_report import summarize


class ReportTests(unittest.TestCase):
    @staticmethod
    def receipt():
        return {'target_location':'A','goal':[1.,0.,0.],'final':[1.,0.,0.],
            'success':True,'stop_confirmed':True,'nav2_status':4,'action_status':4,
            'motion_requested':True,'stop_evidence':{'confirmed':True,
                'source':'/tracer/wheel_odom','disarm_response':True,'nav2_ended':True,
                'gate':{'mode':'hardware','armed':False,'linear':0.,'angular':0.},
                'stable_duration_s':.16,'wheel_samples':[[.01,0.,0.,1],[.08,0.,0.,2],[.17,0.,0.,3]]}}

    def test_platforms_are_separate_and_fake_success_is_not_arrival(self):
        base=self.receipt()
        result=summarize([{**base,'test_platform':'synthetic_ros'},
            {**base,'test_platform':'physical','final':[0.,0.,0.]}])['groups']
        self.assertEqual(result['synthetic_ros']['A']['arrival_rate'],1.)
        self.assertEqual(result['physical']['A']['arrival_rate'],0.)

    def test_unknown_is_not_an_arrival_attempt(self):
        result=summarize([{'target_location':'missing','test_platform':'synthetic_ros','error':'unknown_target: missing'}])
        group=result['groups']['synthetic_ros']['missing']
        self.assertEqual(group['unknown_targets'],1);self.assertIsNone(group['arrival_rate'])

    def test_boolean_only_receipt_is_not_verified(self):
        report=self.receipt();del report['stop_evidence']
        group=summarize([report])['groups']['unlabeled']['A']
        self.assertEqual(group['verified_arrivals'],0)
        self.assertEqual(group['unconfirmed_stops'],1)
        self.assertEqual(group['evidence_errors'],{'stop_evidence_missing':1})

    def test_invalid_stop_receipts_cannot_be_counted(self):
        baseline=self.receipt()
        changes=[('confirmed',False),('disarm_response',False),('nav2_ended',False),
            ('stable_duration_s',.14),('stable_duration_s',float('nan')),
            ('source','/cmd_vel'),('wheel_samples',[[.01,0.,0.,1]]),
            ('wheel_samples',[[.01,0.,0.,1],[.08,0.,0.,1],[.17,0.,0.,3]]),
            ('wheel_samples',[[.01,0.,0.,1],[.08,.02,0.,2],[.17,0.,0.,3]]),
            ('wheel_samples',[[-.01,0.,0.,1],[.08,0.,0.,2],[.17,0.,0.,3]]),
            ('wheel_samples',[[.01,0.,0.,1],[.08,0.,0.,2],[.07,0.,0.,3]]),
            ('wheel_samples',[[.01,0.,0.,1],[.08,float('nan'),0.,2],[.17,0.,0.,3]]),
            ('gate',{'mode':'hardware','armed':False,'linear':.01,'angular':0.}),
            ('gate',{'mode':'hardware','armed':True,'linear':0.,'angular':0.})]
        for key,value in changes:
            with self.subTest(key=key,value=value):
                report=deepcopy(baseline);report['stop_evidence'][key]=value
                self.assertTrue(stop_evidence_errors(report))
                self.assertEqual(summarize([report])['groups']['unlabeled']['A']['verified_arrivals'],0)

    def test_action_status_and_pose_are_independently_checked(self):
        for changes in ({'action_status':6},{'nav2_status':6},{'error':'failure'},
                {'final':[1.,0.,.16]},{'final':[float('nan'),0.,0.]},
                {'final':[1.21,0.,0.]},{'final':None}):
            with self.subTest(changes=changes):
                group=summarize([{**self.receipt(),**changes}])['groups']['unlabeled']['A']
                self.assertEqual(group['verified_arrivals'],0)

    def test_distance_sources_are_kept_separate(self):
        report={**self.receipt(),'straight_distance_m':1.,'planned_length_m':1.4,
            'lio_travelled_m':1.3,'wheel_estimated_distance_m':1.2}
        group=summarize([report])['groups']['unlabeled']['A']
        self.assertEqual(group['straight_distances_m'],[1.])
        self.assertEqual(group['planned_lengths_m'],[1.4])
        self.assertEqual(group['lio_distances_m'],[1.3])
        self.assertEqual(group['wheel_estimated_distances_m'],[1.2])


if __name__=='__main__':unittest.main()
