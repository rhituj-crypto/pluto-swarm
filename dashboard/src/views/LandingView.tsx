import type { DataSourceInfo } from '../data/types';

export interface LandingCard {
  title: string;
  body: string;
}

interface Props {
  title: string;
  lead: string;
  cards: LandingCard[];
  step: string;
  source: DataSourceInfo;
}

/** Simple landing page for tabs whose full workflow arrives in a later step. */
export function LandingView({ title, lead, cards, step, source }: Props) {
  return (
    <main className="landing" aria-labelledby="landing-title">
      <div className="landing-inner">
        <p className="landing-step">{step}</p>
        <h1 id="landing-title">{title}</h1>
        <p className="landing-lead">{lead}</p>
        <div className="landing-grid">
          {cards.map((c) => (
            <section key={c.title} className="landing-card">
              <h2>{c.title}</h2>
              <p>{c.body}</p>
            </section>
          ))}
        </div>
        <p className="landing-note">
          Data source in this build: <strong>{source.label}</strong>. {source.detail}
        </p>
      </div>
    </main>
  );
}
