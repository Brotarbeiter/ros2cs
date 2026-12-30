// Copyright 2019-2021 Robotec.ai
// Modifications Copyright (c) 2026 Jianbin Liu.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Modifications by Jianbin Liu:
// - Removes child entities even when disposal throws and coordinates wait-set locking.
// - Split child entity creation and removal methods into node/Node.Entities.cs.

using System;

namespace ROS2
{
  public partial class Node
  {
    /// <summary> Create a client for this node for a given topic, qos and message type </summary>
    /// <see cref="INode.CreateClient"/>
    public Client<I, O> CreateClient<I, O>(string topic, QualityOfServiceProfile qos = null) where I : Message, new() where O : Message, new()
    {
      Client<I, O> client;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create client");

        client = new Client<I, O>(topic, this, qos);
        clients.Add(client);
      }
      logger.LogInfo("Created Client for topic " + topic);
      return client;
    }

    /// <summary> Remove a client </summary>
    /// <see cref="INode.RemoveClient"/>
    public bool RemoveClient(IClientBase client)
    {
      string topic = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (!clients.Contains(client))
          {
            return false;
          }

          topic = client.Topic;
          try
          {
            // Child disposal is idempotent; its disposed flag prevents double-fini if node disposal races.
            ((INodeChildEntity)client).DisposeFromNode(true);
          }
          finally
          {
            clients.Remove(client);
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      logger.LogInfo("Removing client for topic " + topic);
      return true;
    }

    /// <summary> Create a service for this node for a given topic, callback, qos and message type </summary>
    /// <see cref="INode.CreateService"/>
    public Service<I, O> CreateService<I, O>(string topic, Func<I, O> callback, QualityOfServiceProfile qos = null) where I : Message, new() where O : Message, new()
    {
      Service<I, O> service;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create service");

        service = new Service<I, O>(topic, this, callback, qos);
        services.Add(service);
      }
      logger.LogInfo("Created service for topic " + topic);
      return service;
    }

    /// <summary> Remove a service </summary>
    /// <see cref="INode.RemoveService"/>
    public bool RemoveService(IServiceBase service)
    {
      string topic = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (!services.Contains(service))
          {
            return false;
          }

          topic = service.Topic;
          try
          {
            ((INodeChildEntity)service).DisposeFromNode(true);
          }
          finally
          {
            services.Remove(service);
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      logger.LogInfo("Removing service for topic " + topic);
      return true;
    }

    /// <summary> Create a publisher for this node for a given topic, qos and message type </summary>
    /// <see cref="INode.CreatePublisher"/>
    public Publisher<T> CreatePublisher<T>(string topic, QualityOfServiceProfile qos = null) where T : Message, new()
    {
      Publisher<T> publisher;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create publisher");

        publisher = new Publisher<T>(topic, this, qos);
        publishers.Add(publisher);
      }
      logger.LogInfo("Created Publisher for topic " + topic);
      return publisher;
    }

    /// <summary> Create a subscription for this node for a given topic, callback, qos and message type </summary>
    /// <see cref="INode.CreateSubscription"/>
    public Subscription<T> CreateSubscription<T>(string topic, Action<T> callback, QualityOfServiceProfile qos = null) where T : Message, new()
    {
      Subscription<T> subscription;
      lock (mutex)
      {
        ThrowIfNodeNotUsable("create subscription");

        subscription = new Subscription<T>(topic, this, callback, qos);
        subscriptions.Add(subscription);
      }
      logger.LogInfo("Created subscription for topic " + topic);
      return subscription;
    }

    /// <summary> Remove a publisher </summary>
    /// <see cref="INode.RemovePublisher"/>
    public bool RemovePublisher(IPublisherBase publisher)
    {
      string topic = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (!publishers.Contains(publisher))
          {
            return false;
          }

          topic = publisher.Topic;
          try
          {
            ((INodeChildEntity)publisher).DisposeFromNode(true);
          }
          finally
          {
            publishers.Remove(publisher);
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      logger.LogInfo("Removing publisher for topic " + topic);
      return true;
    }

    /// <summary> Remove a subscription </summary>
    /// <see cref="INode.RemoveSubscription"/>
    public bool RemoveSubscription(ISubscriptionBase subscription)
    {
      string topic = null;
      Ros2cs.TryEnterWaitSetMutex(true);
      try
      {
        lock (mutex)
        {
          if (!subscriptions.Contains(subscription))
          {
            return false;
          }

          topic = subscription.Topic;
          try
          {
            ((INodeChildEntity)subscription).DisposeFromNode(true);
          }
          finally
          {
            subscriptions.Remove(subscription);
          }
        }
      }
      finally
      {
        Ros2cs.ExitWaitSetMutex();
      }

      logger.LogInfo("Removing subscription for topic " + topic);
      return true;
    }
  }
}
