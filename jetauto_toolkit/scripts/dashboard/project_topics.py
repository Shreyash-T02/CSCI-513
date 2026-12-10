"""Watch the CSCI-513 project topics (car0 stack) for the dashboard's Project panel.

Every 2 s: who publishes each configured topic and with what type. If the message type is
importable on this machine (e.g. coord_msgs once that workspace is built and sourced),
subscribe to measure its rate and show a one-line summary of the latest message.
"""
import time

from rosidl_runtime_py import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


def summary(msg, limit=110):
    def flat(d, pre=''):
        for k, v in d.items():
            if isinstance(v, dict):
                yield from flat(v, f'{pre}{k}.')
            elif k not in ('stamp', 'covariance', 'frame_id'):
                yield f'{pre}{k}={round(v, 3) if isinstance(v, float) else v}'
    try:
        s = ' '.join(x for x in flat(message_to_ordereddict(msg)) if not x.startswith('header.'))
    except Exception:
        s = ''
    return s if len(s) <= limit else s[:limit - 1] + '…'


class ProjectTopics:
    def __init__(self, node, cfg):
        self.node, self.items = node, cfg['topics']
        self.subs, self.latest, self.state = {}, {}, []
        node.create_timer(2.0, self.scan)

    def scan(self):
        types = dict(self.node.get_topic_names_and_types())
        out = []
        for it in self.items:
            name = it['topic']
            found = types.get(name, [])
            me = self.node.get_name()   # the dashboard itself publishes the e-stop topics
            pubs = sum(1 for i in self.node.get_publishers_info_by_topic(name) if i.node_name != me)
            typ = found[0] if found else it.get('type', '')
            status = 'no publisher'
            if name not in self.subs and typ:
                try:
                    cls = get_message(typ)
                    self.subs[name] = self.node.create_subscription(
                        cls, name, lambda m, n=name: self.on_msg(n, m), 10)
                except Exception:
                    status = 'type not built here'
            if name in self.subs:
                status = 'no publisher' if not pubs else 'publishing'
            rate = self.node.rates().get(name, {})
            if pubs and rate.get('age') is not None and rate['age'] > 3:
                status = 'silent'
            out.append(dict(topic=name, type=typ.split('/')[-1], note=it.get('note', ''), pubs=pubs,
                            status=status, hz=rate.get('hz', 0.0), age=rate.get('age'),
                            last=self.latest.get(name, '')))
        self.state = out

    def on_msg(self, name, msg):
        self.node.tick(name)
        self.latest[name] = summary(msg)
