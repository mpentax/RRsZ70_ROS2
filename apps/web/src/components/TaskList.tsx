import { terminal, type Task } from "../api.ts";

export function TaskList({ tasks, cancel }: { tasks: Task[]; cancel: (id: string) => void }) {
  if (!tasks.length) {
    return <ul aria-label="Shared ROS tasks" className="task-list"><li className="task-empty">No ROS tasks recorded in this session yet.</li></ul>;
  }
  return <ul aria-label="Shared ROS tasks" className="task-list">{tasks.map(task => {
    const done = terminal(task);
    const badgeClass = task.status === 'succeeded' ? 'good' : task.status === 'executing' || task.status === 'accepted' ? 'warning' : '';
    return <li key={task.id} data-task-id={task.id} className="task-item">
      <div className="task-item-header">
        <div>
          <span className={`badge ${badgeClass}`} style={{ marginRight: 8 }}>{task.status.toUpperCase()}</span>
          <strong>{task.kind}</strong>
          <p className="caption" style={{ margin: '6px 0 0' }}>{task.id} — {task.kind}: {task.status}, phase {task.phase}</p>
        </div>
        <button className={done ? 'quiet' : 'danger'} disabled={done} onClick={() => cancel(task.id)}>Cancel {task.id}</button>
      </div>
      <pre className="readings" style={{ marginBottom: 0 }}>{JSON.stringify({ feedback: task.feedback, result: task.result }, null, 2)}</pre>
    </li>;
  })}</ul>;
}
