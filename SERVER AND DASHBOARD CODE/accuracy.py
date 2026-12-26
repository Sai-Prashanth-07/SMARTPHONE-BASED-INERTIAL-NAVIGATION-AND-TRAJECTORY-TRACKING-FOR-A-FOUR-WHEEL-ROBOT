"""INS against phone GPS, both measured on the same phone at the same moment.

Both start at zero together. After the move, the straight-line distance each
one reports is compared with the distance measured by tape. Straight-line
distance is used because it does not depend on how the two are rotated.
"""
import csv, math, time

FIELDS = ['time','label','mode','true_m','ins_m','gps_m','ins_error_m','gps_error_m',
          'gps_claimed_accuracy_m','duration_s']


class AccuracyTest:
    def __init__(self, path):
        self.path = path
        self.zero = None
        self.note = ''
        self.rows = []
        try:
            with open(path,newline='',encoding='utf-8') as f:
                for row in csv.DictReader(f):
                    self.rows.append({k:row[k] if k in ('time','label','mode') else
                                      float(row[k]) if row[k] else None for k in FIELDS})
        except (OSError,KeyError,ValueError):
            pass

    @staticmethod
    def both(rx):
        return all(rx.tracks.get(k) for k in ('ins','gps'))

    def start(self, rx, now):
        if self.zero:
            raise ValueError('A test is already running')
        if not rx.ready() or not self.both(rx):
            raise ValueError('Both INS and GPS must be streaming. Record in Mode 2, or in Mode 1 after the phone shows "INS comparison ready".')
        self.zero = dict(tracks=dict(rx.tracks),session=rx.session,at=now)
        self.note = ''

    def cancel(self):
        self.zero = None

    def moved(self, rx):
        return {k:math.dist(self.zero['tracks'][k],rx.tracks[k]) for k in ('ins','gps')}

    def finish(self, rx, now, true_m, label):
        if not self.zero:
            raise ValueError('Start a test first')
        if type(true_m) not in (int,float) or not math.isfinite(true_m) or not 0<=true_m<=5000:
            raise ValueError('Enter the taped distance in metres')
        if not isinstance(label,str) or len(label)>60:
            raise ValueError('Use a label of at most 60 characters')
        if rx.session != self.zero['session']:
            self.cancel()
            raise ValueError('The phone recording changed during the test. Start again.')
        if not rx.ready() or not self.both(rx):
            raise ValueError('Wait for fresh INS and GPS data')
        moved = self.moved(rx)
        row = dict(time=time.strftime('%Y-%m-%d %H:%M:%S'),label=label.strip() or f'Test {len(self.rows)+1}',
                   mode=rx.mode,true_m=round(true_m,3),ins_m=round(moved['ins'],3),gps_m=round(moved['gps'],3),
                   ins_error_m=round(abs(moved['ins']-true_m),3),gps_error_m=round(abs(moved['gps']-true_m),3),
                   gps_claimed_accuracy_m=(rx.gps_info or {}).get('accuracy_m'),
                   duration_s=round(now-self.zero['at'],1))
        # Every finished test is kept, whichever one was better.
        self.path.parent.mkdir(exist_ok=True)
        fresh = not self.path.exists()
        with open(self.path,'a',newline='',encoding='utf-8') as f:
            out = csv.DictWriter(f,FIELDS)
            if fresh:
                out.writeheader()
            out.writerow(row)
        self.rows.append(row)
        self.cancel()

    def status(self, rx):
        if self.zero and rx.session != self.zero['session']:
            self.cancel()
            self.note = 'Test cancelled: the phone recording changed.'
        summary = None
        if self.rows:
            def stats(k):
                e = [r[k] for r in self.rows]
                return dict(mean=round(sum(e)/len(e),3),rmse=round(math.sqrt(sum(x*x for x in e)/len(e)),3),worst=max(e))
            summary = dict(tests=len(self.rows),ins=stats('ins_error_m'),gps=stats('gps_error_m'),
                           ins_better=sum(r['ins_error_m']<r['gps_error_m'] for r in self.rows))
        live = self.moved(rx) if self.zero and self.both(rx) else None
        return dict(running=self.zero is not None,available=self.both(rx),live=live,note=self.note,
                    rows=self.rows[-12:],summary=summary)
