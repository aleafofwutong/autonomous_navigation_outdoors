import { TerminalSquare } from 'lucide-react'

export function CommandLog({ entries }) {
  return (
    <section className="event-section" aria-labelledby="event-title">
      <div className="event-heading">
        <TerminalSquare aria-hidden="true" />
        <h2 id="event-title">命令记录</h2>
      </div>
      <div className="event-table" role="log" aria-live="polite">
        {entries.map((entry) => (
          <div className="event-row" key={entry.id}>
            <time>{entry.time}</time>
            <span className={`event-level ${entry.level}`}>{entry.kind}</span>
            <span>{entry.message}</span>
          </div>
        ))}
      </div>
    </section>
  )
}
