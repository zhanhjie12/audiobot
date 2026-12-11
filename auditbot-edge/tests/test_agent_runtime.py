"""闭环测试：工具选择与执行器证据分离，失败/取消不允许恢复旧任务。"""
import asyncio
import json
import time
import unittest
from unittest.mock import AsyncMock, patch

from fastapi import FastAPI
from fastapi.testclient import TestClient

from backend import direct_control as direct
from backend.agent_runtime import AgentContext, AgentService, AgentInput, agent_router


def calls(*items):
    return {'content':None,'tool_calls':[{'id':str(i),'type':'function','function':{'name':name,'arguments':json.dumps(args)}} for i,(name,args) in enumerate(items)]}


class AgentTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.car=direct.DemoController()
        self.ctx=AgentContext('test-session',self.car,lambda:{'objects':[]})
        direct.simulation_sessions['test-session']=self.car
        self.ctx.scene[0].update(x=.35,y=0)
        self.service=AgentService(lambda:{'model':'fake','base_url':'https://example.test','_api_key':'test'},lambda:{'objects':[]})
        self.service.contexts['test-session']=self.ctx

    async def asyncTearDown(self):
        await self.service.close()
        direct.simulation_sessions.pop('test-session',None)

    def prepare(self):
        self.ctx.invoke('get_robot_status',{})
        self.ctx.invoke('get_semantic_map',{})
        return self.ctx.invoke('navigate_to_target',{'target_id':'cup-001'})

    async def advance(self,seconds=2):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            self.car.tick()
            if self.ctx.task_view()['status'] in ('succeeded','failed','cancelled'):
                return self.ctx.task_view()
            await asyncio.sleep(.03)
        return self.ctx.task_view()

    async def test_confirm_move_stop_evidence_and_idempotency(self):
        task=self.prepare()
        self.assertEqual(task['status'],'awaiting_confirmation')
        self.assertEqual(self.car.command,(0,0))
        self.ctx.confirm(task['task_id'])
        self.ctx.confirm(task['task_id'])
        self.assertEqual(len(self.ctx.runners),1)
        result=await self.advance()
        self.assertEqual(result['status'],'succeeded')
        self.assertTrue(result['evidence']['stopped'])
        self.assertTrue(result['evidence']['target_reobserved'])
        self.assertGreater(self.car.pose[0],0)
        self.assertEqual(self.car.command,(0,0))
        self.assertEqual(self.ctx.confirm(task['task_id'])['status'],'succeeded')

    async def test_cancel_disconnect_and_estop_do_not_resume(self):
        for mode in ('cancel','disconnect','estop'):
            with self.subTest(mode=mode):
                car=direct.DemoController()
                ctx=AgentContext(mode,car,lambda:{'objects':[]})
                ctx.reads.update(['get_robot_status','get_semantic_map'])
                task=ctx.prepare('cup-001')
                ctx.confirm(task['task_id'])
                await asyncio.sleep(.01)
                if mode=='disconnect':ctx.disconnect()
                elif mode=='estop':car.on_manual_stop('用户急停');car.stop(latch=True)
                else:ctx.cancel_active()
                car.tick()
                self.assertEqual(ctx.task_view()['status'],'cancelled')
                self.assertEqual(car.command,(0,0))
                self.assertIsNone(car.owner)
                ctx.disconnect()
                await asyncio.gather(*list(ctx.runners),return_exceptions=True)

    async def test_stale_missing_moved_and_unread_target_rejected(self):
        with self.assertRaises(ValueError):self.ctx.prepare('cup-001')
        self.ctx.reads.update(['get_robot_status','get_semantic_map'])
        self.ctx.scene[0]['seen']-=100
        with self.assertRaises(ValueError):self.ctx.prepare('cup-001')
        self.ctx.invoke('inspect_scene',{})
        task=self.ctx.prepare('cup-001')
        self.ctx.scene[0]['x']+=1
        self.assertEqual(self.ctx.confirm(task['task_id'])['status'],'failed')
        with self.assertRaises(ValueError):self.ctx.prepare('unknown-target')

    async def test_blocked_localization_and_timeout_fail(self):
        for scenario in ('blocked','localization_lost','normal'):
            self.ctx.reset_scene(scenario)
            task=self.prepare()
            self.ctx.navigation_timeout=.01 if scenario=='normal' else 30
            self.ctx.confirm(task['task_id'])
            result=await self.advance(.5)
            self.assertEqual(result['status'],'failed')
            self.assertEqual(self.car.command,(0,0))

    async def test_real_tool_loop_prepares_and_duplicate_request_is_cached(self):
        responses=[calls(('get_robot_status',{}),('get_semantic_map',{})),
                   calls(('navigate_to_target',{'target_id':'cup-001'})),{'content':'请确认导航任务。'}]
        payload=AgentInput(session_id='test-session',request_id='request-one',message='前往 cup-001')
        with patch('backend.agent_runtime.model_turn',new=AsyncMock(side_effect=responses)) as model:
            result=await self.service.run(payload)
            repeated=await self.service.run(payload)
            self.assertEqual(result,repeated)
            self.assertEqual(model.await_count,3)
            tool_results=model.call_args_list[1].args[0]
            self.assertTrue(any(item['role']=='tool' for item in tool_results))
        self.assertEqual(result['task']['status'],'awaiting_confirmation')
        self.assertEqual(self.car.command,(0,0))

    async def test_unknown_tool_and_real_navigation_never_move(self):
        with self.assertRaises(ValueError):self.ctx.invoke('run_shell',{'command':'test'})
        real=AgentContext('',None,lambda:{'objects':[]})
        with self.assertRaises(ValueError):real.prepare('cup-001')
        self.assertFalse(real.status()['navigation_available'])

    async def test_multiple_navigation_calls_reject_entire_batch(self):
        responses=[calls(('get_robot_status',{}),('get_semantic_map',{})),
                   calls(('navigate_to_target',{'target_id':'cup-001'}),
                         ('navigate_to_target',{'target_id':'cup-001'})),
                   {'content':'规划被拒绝'}]
        payload=AgentInput(session_id='test-session',request_id='multi-step',message='连续导航两次')
        with patch('backend.agent_runtime.model_turn',new=AsyncMock(side_effect=responses)):
            result=await self.service.run(payload)
        self.assertIsNone(result['task'])
        self.assertEqual(self.car.command,(0,0))
        self.assertTrue(all(item['result'].get('ok') is False for item in result['trace']
                            if item['tool']=='navigate_to_target'))

    async def test_multiple_targets_require_user_selected_id(self):
        self.ctx.reset_scene('ambiguous')
        with self.assertRaises(ValueError):self.prepare()
        self.ctx.instruction='前往 cup-002'
        task=self.ctx.prepare('cup-002')
        self.assertEqual(task['target']['target_id'],'cup-002')


class AgentWebSocketTest(unittest.TestCase):
    def test_same_websocket_car_and_manual_stop_cancel_task(self):
        service=AgentService(lambda:{},lambda:{'objects':[]})
        app=FastAPI()
        app.include_router(direct.router)
        app.include_router(agent_router(service))
        with TestClient(app) as client:
            with client.websocket_connect('/ws/demo',headers={'origin':'http://testserver'}) as ws:
                ws.send_json({})
                state=ws.receive_json()
                sid=state['agent_session']
                task=client.post('/api/agent/demo',json={'session_id':sid}).json()['task']
                body={'session_id':sid,'task_id':task['task_id']}
                self.assertEqual(client.post('/api/agent/confirm',json=body).json()['status'],'running')
                ws.send_json({'type':'stop'})
                while ws.receive_json()['type']!='accepted':pass
                result=client.get('/api/agent/state',params={'session_id':sid}).json()
                self.assertEqual(result['task']['status'],'cancelled')
                self.assertEqual(client.post('/api/agent/confirm',json=body).json()['status'],'cancelled')
            self.assertNotIn(sid,direct.simulation_sessions)
            self.assertEqual(client.post('/api/agent/confirm',json=body).status_code,409)
