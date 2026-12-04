"""One explicit named-target request, with own-goal cancellation and saved receipt.

Default is a plan only. --execute is required to contact the Navigate service.
This client never publishes velocity or calls the arm service.
"""
import argparse
import json
import math
from pathlib import Path
import signal
import time
import uuid

from task2_report import arrival_evidence_errors, stop_evidence_errors


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', required=True)
    parser.add_argument('--namespace', default='/classroom')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--cancel-after', type=float, help='Cancel this goal after N seconds from submission')
    parser.add_argument('--deadline', type=float, default=240.)
    parser.add_argument('--cancel-window', type=float, default=20.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    for value in (args.deadline, args.cancel_window, args.cancel_after):
        if value is not None and (not math.isfinite(value) or value <= 0):
            parser.error('Time limits must be finite and positive')
    if not args.target.strip() or any(ord(c) < 32 for c in args.target) or args.target.startswith('coordinate:'):
        parser.error('Use a named target; coordinate requests belong to the existing gateway')
    if args.execute and args.output is None:
        parser.error('--execute requires a new --output receipt path')
    return args


def execute(args):
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from classroom_interfaces.action import Navigate

    task_id = uuid.uuid4().hex
    receipt = {'task_id': task_id, 'target_location': args.target, 'success': False,
               'stop_confirmed': False, 'test_platform': 'unlabeled',
               'error': 'client_result_unconfirmed'}
    metadata = {'cancel_requested': False, 'cancel_reason': None, 'result_received': False}
    interrupted = [False]
    previous = {sig: signal.signal(sig, lambda *_: interrupted.__setitem__(0, True))
                for sig in (signal.SIGINT, signal.SIGTERM)}
    node = client = None
    sent = handle = result = cancellation = None
    initialized = False
    try:
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = Node('task2_field_client_' + task_id[:8])
        client = ActionClient(node, Navigate, args.namespace.rstrip('/') + '/navigation/navigate')
        if not client.wait_for_server(timeout_sec=3.):
            raise RuntimeError('navigate_service_unavailable')
        if interrupted[0]:
            raise RuntimeError('interrupted_before_submission')
        sent = client.send_goal_async(Navigate.Goal(task_id=task_id, target_location=args.target))
        start = time.monotonic()
        handle = result = cancellation = None
        cancel_started = None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            now = time.monotonic()
            if cancel_started is None:
                reason = ('signal' if interrupted[0] else 'client_deadline' if now-start >= args.deadline else
                          'scheduled_cancel' if args.cancel_after is not None and now-start >= args.cancel_after else None)
                if reason:
                    cancel_started = now
                    metadata.update(cancel_requested=True, cancel_reason=reason)
            if handle is None and sent.done():
                handle = sent.result()
                metadata['accepted'] = bool(handle.accepted)
                if not handle.accepted:
                    receipt['error'] = 'navigate_goal_rejected'
                    break
                result = handle.get_result_async()
            if cancel_started is not None and handle is not None and cancellation is None:
                cancellation = handle.cancel_goal_async()
            if result is not None and result.done():
                response = result.result()
                value = json.loads(response.result.message)
                if not isinstance(value, dict) or value.get('task_id') != task_id:
                    raise RuntimeError('result_task_id_mismatch')
                receipt = value
                metadata['result_received'] = True
                metadata['reported_action_status'] = value.get('action_status')
                metadata['reported_success'] = response.result.success
                receipt['action_status'] = response.status
                if response.result.success is not receipt.get('success'):
                    receipt['success'] = False
                    receipt['error'] = 'result_success_mismatch'
                break
            if cancel_started is not None and now-cancel_started >= args.cancel_window:
                receipt['error'] = 'acceptance_unconfirmed' if handle is None else 'result_unconfirmed_after_cancel'
                break
        if cancellation is not None and cancellation.done():
            metadata['cancel_acknowledged'] = bool(cancellation.result().goals_canceling)
    except Exception as error:
        receipt['error'] = str(error)
        metadata['client_error'] = str(error)
        # Retain ROS while canceling our own outstanding goal after a client
        # error too. Never treat an exception or node shutdown as a stop.
        if node is not None and sent is not None:
            end = time.monotonic() + args.cancel_window
            metadata['cancel_requested'] = True
            metadata['cancel_reason'] = 'client_error'
            try:
                while rclpy.ok() and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)
                    if handle is None and sent.done():
                        handle = sent.result()
                        if not handle.accepted:
                            break
                        result = handle.get_result_async()
                    if handle is not None and handle.accepted and cancellation is None:
                        cancellation = handle.cancel_goal_async()
                    if result is not None and result.done():
                        response = result.result()
                        value = json.loads(response.result.message)
                        if isinstance(value, dict) and value.get('task_id') == task_id:
                            receipt = value
                            receipt['action_status'] = response.status
                            receipt['success'] = False
                            receipt['error'] = 'field_client_error:' + metadata['client_error']
                            metadata['result_received'] = True
                        break
            except Exception as cleanup_error:
                metadata['cleanup_error'] = str(cleanup_error)
    finally:
        metadata['arrival_evidence_errors'] = arrival_evidence_errors(receipt)
        metadata['stop_evidence_errors'] = stop_evidence_errors(receipt)
        receipt['field_client'] = metadata
        if client is not None:
            client.destroy()
        if node is not None:
            node.destroy_node()
        if initialized and rclpy.ok():
            rclpy.shutdown()
        for sig, handler in previous.items():
            signal.signal(sig, handler)
    return receipt


def main(argv=None):
    args = arguments(argv)
    if not args.execute:
        print(json.dumps({'execute': False, 'target': args.target, 'namespace': args.namespace,
                          'cancel_after_s': args.cancel_after, 'deadline_s': args.deadline,
                          'note': 'Plan only. No ROS initialization or goal submission.'}, indent=2))
        return 0
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve the receipt before contacting ROS; an existing record is never overwritten.
    with args.output.open('x', encoding='utf-8') as stream:
        json.dump({'success': False, 'stop_confirmed': False, 'error': 'client_running_result_pending'}, stream)
        stream.flush()
        receipt = execute(args)
        stream.seek(0)
        json.dump(receipt, stream, indent=2, ensure_ascii=False)
        stream.truncate()
    print(json.dumps(receipt, indent=2, ensure_ascii=False))
    return 0 if not receipt['field_client']['arrival_evidence_errors'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
